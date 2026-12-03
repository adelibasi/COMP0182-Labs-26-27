"""Public CBS outcomes; either equal-cost crossing order is accepted."""

import copy
import os
import unittest
from types import SimpleNamespace

from exercises.supplied.constraints import VertexConstraint
from exercises.supplied.grid import Grid
from exercises.supplied.paths import sum_of_costs
from exercises.supplied.planner_api import SearchLimitReached
from plan_view import branch_stages
from planning_case import Robot
from schedule_io import footprint_radius, validate_schedule

from tests.solver_api import load

CBS = load("cbs_plan", "cbs")
LOW_LEVEL = load("space_time_a_star", "space_time_astar")


def scenario_for(grid, starts, goals):
    robots = {name: Robot(start, goals[name]) for name, start in starts.items()}
    return SimpleNamespace(grid=grid, robots=robots, costmap=grid.as_costmap)


class ReplanTests(unittest.TestCase):
    def test_root_and_child_keep_separate_paths_and_constraints(self):
        search_class = load("CBS", "cbs")
        grid = Grid(3, 2, (0,) * 6)
        costmap = grid.as_costmap()
        starts = {"A": (0, 0), "B": (0, 1)}
        goals = {"A": (2, 0), "B": (2, 1)}
        search = search_class(costmap, starts, goals, LOW_LEVEL)
        root = search.root_node()
        rule = ("A", VertexConstraint((1, 0), 1))
        child = search.replan_child(root, rule)
        self.assertEqual((root.cost, child.cost), (4, 5))
        self.assertEqual(root.constraints, frozenset())
        self.assertEqual(child.constraints, frozenset({rule}))
        self.assertEqual(root.paths["A"], [(0, 0), (1, 0), (2, 0)])
        self.assertEqual(child.paths["A"], [(0, 0), (0, 0), (1, 0), (2, 0)])
        self.assertEqual(child.paths["B"], root.paths["B"])

    def test_only_the_constrained_robot_waits(self):
        paths = {"A": [(0, 1), (1, 1), (2, 1)], "B": [(1, 0), (1, 1), (1, 2)]}
        original = copy.deepcopy(paths)
        scenario = scenario_for(
            Grid(3, 3, (0,) * 9),
            {name: path[0] for name, path in paths.items()},
            {name: path[-1] for name, path in paths.items()},
        )
        _, *children = branch_stages(scenario, paths, "conflicts")
        self.assertCountEqual(
            [(stage["title"], stage["paths"]) for stage in children],
            [
                (f"Constrain {name}", original | {name: [path[0], *path]})
                for name, path in original.items()
            ],
        )
        self.assertEqual(paths, original)


class CBSTests(unittest.TestCase):
    def check_solution(self, grid, starts, goals, expected_cost, *, min_separation_m=0.0):
        before = copy.deepcopy((starts, goals))
        scenario = scenario_for(grid, starts, goals)
        with self.subTest(
            starts=starts,
            goals=goals,
            step_m=grid.resolution,
            expected_cost=expected_cost,
        ):
            paths = CBS(
                nav2_cost_map=scenario.costmap(),
                starts=starts,
                goals=goals,
                low_level=LOW_LEVEL, min_separation_m=min_separation_m,
            )
            with self.subTest(returned=paths):
                validate_schedule(scenario, paths)
                self.assertEqual(sum_of_costs(paths), expected_cost)
            self.assertEqual((starts, goals), before)

    def test_swap_in_a_corridor_with_one_passing_bay(self):
        """Either robot can use the middle bay. Minimum total cost is seven."""
        self.check_solution(
            Grid(3, 2, (0, 0, 0, 254, 0, 254)),
            {"A": (0, 0), "B": (2, 0)},
            {"A": (2, 0), "B": (0, 0)},
            7,
        )

    def test_nearby_safe_pass(self):
        """On one-metre cells both moves can finish in one tick."""
        self.check_solution(
            Grid(2, 2, (0, 0, 254, 0)),
            {"A": (0, 0), "B": (1, 0)},
            {"A": (1, 0), "B": (1, 1)},
            2,
        )

    def test_half_metre_turn_with_point_robots(self):
        grid = Grid(2, 2, (0, 0, 254, 0), resolution=0.5)
        starts = {"A": (0, 0), "B": (1, 0)}
        goals = {"A": (1, 0), "B": (1, 1)}
        paths = CBS(
            nav2_cost_map=grid.as_costmap(), starts=starts, goals=goals,
            low_level=LOW_LEVEL,
        )
        self.assertEqual(paths, {name: [starts[name], goals[name]] for name in starts})
        self.assertEqual(sum_of_costs(paths), 2)

    @unittest.skipUnless(os.environ.get("TEST_CLEARANCE") == "1", "set TEST_CLEARANCE=1")
    def test_replay_uses_the_case_resolution(self):
        paths = {"A": [(0, 0), (1, 0)], "B": [(1, 0), (1, 1)]}
        starts = {name: path[0] for name, path in paths.items()}
        goals = {name: path[-1] for name, path in paths.items()}
        for step_m, clear in [(0.5, False), (1.0, True)]:
            with self.subTest(step_m=step_m):
                grid = Grid(2, 2, (0, 0, 254, 0), resolution=step_m)
                stage, = branch_stages(
                    scenario_for(grid, starts, goals), paths, "detect",
                    min_separation_m=2 * footprint_radius(),
                )
                self.assertEqual(stage["conflict"] is None, clear)

    @unittest.skipUnless(os.environ.get("TEST_CLEARANCE") == "1", "set TEST_CLEARANCE=1")
    def test_turn_needs_clearance_between_ticks(self):
        """On half-metre cells, the following robot must wait one tick."""
        self.check_solution(
            Grid(2, 2, (0, 0, 254, 0), resolution=0.5),
            {"A": (0, 0), "B": (1, 0)},
            {"A": (1, 0), "B": (1, 1)},
            3, min_separation_m=2 * footprint_radius(),
        )

    def test_three_agents_share_the_schedule(self):
        self.check_solution(
            Grid(3, 3, (0,) * 9),
            {"A": (0, 0), "B": (2, 0), "C": (0, 2)},
            {"A": (2, 0), "B": (0, 0), "C": (2, 2)},
            8,
        )

    def test_already_clear_pair(self):
        self.check_solution(
            Grid(3, 2, (0,) * 6),
            {"A": (0, 0), "B": (0, 1)},
            {"A": (2, 0), "B": (2, 1)},
            4,
        )

    def test_resolves_vertex_conflict(self):
        self.check_solution(
            Grid(3, 2, (0,) * 6),
            {"A": (0, 0), "B": (2, 0)},
            {"A": (2, 0), "B": (0, 0)},
            6,
        )

    def test_resolves_edge_swap(self):
        self.check_solution(
            Grid(2, 2, (0,) * 4),
            {"A": (0, 0), "B": (1, 0)},
            {"A": (1, 0), "B": (0, 0)},
            4,
        )

    def test_robot_at_goal_still_occupies_its_cell(self):
        self.check_solution(
            Grid(3, 2, (0,) * 6),
            {"A": (1, 0), "B": (0, 0)},
            {"A": (1, 0), "B": (2, 0)},
            4,
        )

    def test_infeasible_child_keeps_its_sibling_and_inherited_rules(self):
        # Isolate the CBS decision: the injected planner rejects A's branch.
        calls = []
        starts = {"A": (0, 0), "B": (1, 0)}

        def plan(**kwargs):
            start = kwargs["start_point"]
            rules = frozenset(kwargs["vertex_constraints"]) | frozenset(
                kwargs["edge_constraints"]
            )
            calls.append((start, rules))
            if start == starts["A"] and rules:
                return []
            return LOW_LEVEL(**kwargs)

        paths = CBS(
            nav2_cost_map=Grid(2, 2, (0,) * 4).as_costmap(),
            starts=starts,
            goals={"A": (1, 0), "B": (0, 0)},
            low_level=plan,
        )
        self.assertEqual(sum_of_costs(paths), 4)
        self.assertEqual(paths["A"], [(0, 0), (1, 0)])
        b_rules = [rules for start, rules in calls if start == starts["B"]]
        self.assertTrue(
            any(
                len(first) == 1 and first < later
                for first in b_rules
                for later in b_rules
            )
        )
        self.assertEqual(sum(not rules for _, rules in calls), 2)

    def test_disconnected_root_is_infeasible(self):
        self.assertIsNone(
            CBS(
                nav2_cost_map=Grid(3, 1, (0, 254, 0)).as_costmap(),
                starts={"A": (0, 0), "B": (2, 0)},
                goals={"A": (2, 0), "B": (0, 0)},
                low_level=LOW_LEVEL,
            )
        )

    def test_budget_exhaustion_is_not_a_no_solution_result(self):
        with self.assertRaises(SearchLimitReached):
            CBS(
                nav2_cost_map=Grid(2, 1, (0, 0)).as_costmap(),
                starts={"A": (0, 0), "B": (1, 0)},
                goals={"A": (1, 0), "B": (0, 0)},
                low_level=LOW_LEVEL,
                max_expansions=12,
            )

    def test_queue_empties_on_last_allowed_expansion(self):
        def root_paths_only(**kwargs):
            if kwargs["vertex_constraints"] or kwargs["edge_constraints"]:
                return []
            return LOW_LEVEL(**kwargs)

        self.assertIsNone(CBS(
            nav2_cost_map=Grid(2, 1, (0, 0)).as_costmap(),
            starts={"A": (0, 0), "B": (1, 0)},
            goals={"A": (1, 0), "B": (0, 0)},
            low_level=root_paths_only, max_expansions=1,
        ))


if __name__ == "__main__":
    unittest.main()
