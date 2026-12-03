"""Generate Task 2 views and export the final schedule."""

import argparse
import json
import sys
from dataclasses import asdict
from pathlib import Path

from yaml import YAMLError

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from exercises.space_time_astar import space_time_a_star
from exercises.supplied.constraints import EdgeConstraint, VertexConstraint
from exercises.supplied.paths import sum_of_costs
from exercises.supplied.planner_api import SearchLimitReached
from planning_case import CELL_SIZE_M, DEFAULT_CASE, DEFAULT_MAP, load_case, print_case
from schedule_io import footprint_radius, validate_schedule, write_schedule

TEMPLATE = Path(__file__).with_name("plan_view.html")


def replay_stage(title, paths, description, conflict=None):
    """Describe one real planning result for the replay page."""
    return {
        "title": title,
        "paths": paths,
        "description": description,
        "cost": sum_of_costs(paths) if paths else None,
        "conflict": asdict(conflict) if conflict is not None else None,
    }


def save_replay(filename, scenario, stages):
    """Write a self-contained HTML page with the selected paths."""
    grid = scenario.grid
    data = {
        "step_m": CELL_SIZE_M,
        "rows": [
            "".join(
                "." if grid.passable((x, y)) else "#"
                for x in range(grid.width)
            )
            for y in reversed(range(grid.height))
        ],
        "robots": {
            name: asdict(robot) for name, robot in scenario.robots.items()
        },
        "stages": stages,
    }
    # Escaping '<' prevents JSON text from closing the HTML script element.
    payload = json.dumps(data).replace("<", "\\u003c")
    html = TEMPLATE.read_text().replace("__PLAN_DATA__", payload, 1)
    destination = Path(filename)
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(html, encoding="utf-8")


def independent_paths(scenario):
    """Run the local A* planner for each robot's endpoints."""
    paths = {
        name: space_time_a_star(
            nav2_cost_map=scenario.costmap(),
            start_point=robot.start,
            goal_point=robot.goal,
        )
        for name, robot in scenario.robots.items()
    }
    validate_schedule(scenario, paths, independent=True)
    return paths


def branch_stages(scenario, paths, part, *, min_separation_m=0.0):
    """Show one conflict, then its two alternatives or replanned children."""
    from exercises.conflicts import conflict_to_constraint, detect_conflict

    def detect(routes):
        return detect_conflict(
            routes, step_m=scenario.grid.resolution, min_separation_m=min_separation_m,
        )

    conflict = detect(paths)
    clear = "These routes pass the selected conflict checks."
    stages = [
        replay_stage(
            "Independent routes", paths, "" if conflict else clear, conflict
        )
    ]
    if conflict is None or part == "detect":
        return stages

    alternatives = tuple(conflict_to_constraint(conflict))
    if sorted(name for name, _ in alternatives) != sorted(conflict.agents):
        raise ValueError("Split must return one alternative per agent")
    if part != "split":
        from exercises.cbs import CBS, CBSNode
        from exercises.space_time_astar import space_time_a_star

        search = CBS(
            scenario.costmap(),
            {name: robot.start for name, robot in scenario.robots.items()},
            {name: robot.goal for name, robot in scenario.robots.items()},
            space_time_a_star, min_separation_m=min_separation_m,
        )
        parent = CBSNode(paths, frozenset())
    for name, rule in alternatives:
        if isinstance(rule, VertexConstraint):
            cells = [rule.cell]
        elif isinstance(rule, EdgeConstraint):
            cells = [rule.source, rule.target]
        else:
            raise TypeError("Expected a vertex or directed edge constraint")
        forbidden = " → ".join(map(str, cells))
        description = (
            f"Robot {name} must avoid {forbidden} at step {rule.step}."
        )
        child, remaining = paths, None
        if part == "split":
            description += " Original routes before replanning."
        else:
            node = search.replan_child(parent, (name, rule))
            child = node.paths if node is not None else None
            remaining = detect(child) if child else None
            if child is None:
                description += " No feasible route for this child."
            elif remaining is None:
                description += " " + clear
        stage = replay_stage(
            f"Constrain {name}", child, description, remaining
        )
        if part == "split":
            stage["cost"] = None
        stage["constraint"] = {"step": rule.step, "cells": cells}
        stages.append(stage)
    return stages


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, default=DEFAULT_MAP)
    parser.add_argument("--case", type=Path, default=DEFAULT_CASE)
    parser.add_argument(
        "view", choices=("independent", "branches", "schedule")
    )
    parser.add_argument("output", type=Path)
    parser.add_argument(
        "--part", choices=("detect", "split", "conflicts"), default="conflicts"
    )
    parser.add_argument("--max-expansions", type=int, default=10000)
    args = parser.parse_args()
    scenario = load_case(args.map, args.case)
    output = args.output

    if args.view == "schedule":
        from exercises.cbs import cbs_plan
        from exercises.space_time_astar import space_time_a_star

        if output.suffix == ".html":
            parser.error("Choose a JSON output distinct from the HTML view.")
        paths = cbs_plan(
            nav2_cost_map=scenario.costmap(),
            starts={
                name: robot.start for name, robot in scenario.robots.items()
            },
            goals={
                name: robot.goal for name, robot in scenario.robots.items()
            },
            low_level=space_time_a_star,
            max_expansions=args.max_expansions,
            min_separation_m=2 * footprint_radius(),
        )
        if paths is None:
            raise ValueError("CBS found no feasible schedule")
        write_schedule(output, scenario, paths)
        print(output)
        output = output.with_suffix(".html")
        stages = [
            replay_stage(
                "CBS solution", paths, "All routes passed the schedule checks."
            )
        ]
    else:
        paths = independent_paths(scenario)
        if args.view == "branches":
            stages = branch_stages(scenario, paths, args.part)
        else:
            print_case(scenario)
            stages = [
                replay_stage(
                    "Independent routes", paths, "Find the first conflict."
                )
            ]

    save_replay(output, scenario, stages)
    print(output)


if __name__ == "__main__":
    try:
        main()
    except (
        OSError,
        TypeError,
        ValueError,
        YAMLError,
        NotImplementedError,
        SearchLimitReached,
    ) as error:
        sys.exit(str(error))
