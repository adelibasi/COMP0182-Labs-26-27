#!/usr/bin/env python3
"""Plan from one surveyed Nav2 costmap and the robots' current map-frame poses."""

import argparse
import math
import sys
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.utilities import remove_ros_args
from tf2_ros import Buffer, TransformListener


def read_inputs(node, goals):
    from scripts.ros_planning_inputs import read_planning_inputs

    # Subscribe afresh so the planning phase cannot reuse a survey-time pose.
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    try:
        return read_planning_inputs(node, buffer, goals)
    finally:
        listener.unregister()


def plan_and_validate(*, nav2_cost_map, starts, goals, radius):
    from exercises.cbs import cbs_plan
    from exercises.space_time_astar import space_time_a_star
    from exercises.supplied.grid import Grid
    from exercises.supplied.paths import validate_path
    from scripts.schedule_io import validate_clearance

    paths = cbs_plan(
        nav2_cost_map=nav2_cost_map, starts=starts, goals=goals,
        low_level=space_time_a_star, min_separation_m=2 * radius,
    )
    if paths is None:
        return None
    if set(paths) != set(starts):
        raise ValueError("Native schedule must contain a path for every robot")
    grid = Grid.from_costmap(nav2_cost_map)
    for name, path in paths.items():
        validate_path(grid, starts[name], goals[name], path, allow_wait=True)
    validate_clearance(paths, grid.resolution, radius)
    return paths


def main():
    from exercises.supplied.costmap import plan_from_inputs

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, help="survey robot namespace")
    parser.add_argument(
        "--goal", action="append", nargs=3, required=True,
        metavar=("ROBOT", "X", "Y"), help="goal in map metres, once per robot",
    )
    parser.add_argument("--nav-tuning", required=True, type=Path, help="active nav_tuning.yaml")
    parser.add_argument("--planning-factor", type=int, choices=(1, 2), default=1)
    args = parser.parse_args(remove_ros_args()[1:])
    goals = {}
    for name, x, y in args.goal:
        if name in goals:
            parser.error(f"duplicate goal for {name}")
        x, y = float(x), float(y)
        if not (math.isfinite(x) and math.isfinite(y)):
            parser.error(f"{name} goal must have finite map coordinates")
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.pose.position.x, goal.pose.position.y = x, y
        goal.pose.orientation.w = 1.0
        goals[name] = goal
    if args.source not in goals:
        parser.error("--source must name a robot with a --goal")
    tuning = yaml.safe_load(args.nav_tuning.read_text())

    rclpy.init()
    node = rclpy.create_node("native_costmap_planner")
    try:
        survey, _, _ = read_inputs(node, {args.source: goals[args.source]})[args.source]
        input(f"Survey retained from {args.source}. "
              "Press Enter when all robots are localised and Nav2 is ready. ")
        inputs = read_inputs(node, goals)
        _, current, goal = inputs[args.source]
        inputs[args.source] = (survey, current, goal)
        paths = plan_from_inputs(
            inputs,
            source_robot=args.source,
            planning_factor=args.planning_factor,
            body_radius_m=tuning["body_radius_m"],
            body_clearance_m=tuning["body_clearance_m"],
            planner=plan_and_validate,
            radius=math.sqrt(2) * (tuning["body_radius_m"] + tuning["body_clearance_m"]),
        )
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    if paths is None:
        raise SystemExit("No feasible plan")
    for name, path in paths.items():
        print(f"{name}: {path}")


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from exercises.supplied.planner_api import SearchLimitReached

    try:
        main()
    except (OSError, ValueError, NotImplementedError, SearchLimitReached) as error:
        raise SystemExit(str(error)) from error
