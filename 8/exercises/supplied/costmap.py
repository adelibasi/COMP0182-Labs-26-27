"""Prepare a Nav2 costmap snapshot for robot-centre planning."""

import math
from copy import deepcopy

from exercises.supplied.grid import Grid


def prepare_costmap(costmap, *, body_radius_m, body_clearance_m, planning_factor=1):
    """Prepare native footprint clearance, then optionally group cells in 2×2 blocks.

    Call once per snapshot with the square footprint settings from nav_tuning.
    Only lethal (254) and unknown (255) cells generate additional clearance.
    Require clearance for the whole centre cell. A straight move between
    adjacent centres stays inside the union of their two closed cells.
    """
    meta = costmap.metadata
    width, height = meta.size_x, meta.size_y
    data = costmap.data
    if width <= 0 or height <= 0 or len(data) != width * height:
        raise ValueError("Invalid costmap dimensions")
    if type(planning_factor) is not int or planning_factor not in (1, 2):
        raise ValueError("planning_factor must be the integer 1 or 2")
    if planning_factor == 2 and (width % 2 or height % 2):
        raise ValueError(
            f"planning_factor=2 requires even width and height, got {width}×{height}"
        )
    if not math.isfinite(meta.resolution) or meta.resolution <= 0:
        raise ValueError("Costmap resolution must be finite and positive")
    if not math.isfinite(body_radius_m) or body_radius_m <= 0:
        raise ValueError("Body half-width must be finite and positive")
    if not math.isfinite(body_clearance_m) or body_clearance_m < 0:
        raise ValueError("Body clearance must be finite and non-negative")

    half_width = body_radius_m + body_clearance_m
    radius_cells = math.hypot(half_width, half_width) / meta.resolution
    costs = [max(cost, 253) for cost in data]
    if radius_cells < min(width, height) / 2:
        # The outer face of a cell must clear the map boundary.
        border = math.floor(radius_cells) + 1
        offsets = range(-border, border + 1)
        # Distance between two closed cell squares, in cells. Each square
        # contributes half a cell to the extent along each axis.
        obstacle_offsets = [
            dy * width + dx
            for dy in offsets
            for dx in offsets
            if math.hypot(max(abs(dx) - 1, 0), max(abs(dy) - 1, 0)) <= radius_cells
        ]
        for y in range(border, height - border):
            for x in range(border, width - border):
                index = y * width + x
                if data[index] < 253 and all(
                    data[index + offset] < 254 for offset in obstacle_offsets
                ):
                    costs[index] = data[index]

    prepared = deepcopy(costmap)
    if planning_factor == 2:
        coarse_costs = []
        for y in range(0, height, 2):
            for x in range(0, width, 2):
                lower = y * width + x
                upper = lower + width
                coarse_costs.append(
                    max(costs[lower], costs[lower + 1], costs[upper], costs[upper + 1])
                )
        costs = coarse_costs
        prepared.metadata.size_x = width // 2
        prepared.metadata.size_y = height // 2
        prepared.metadata.resolution = meta.resolution * 2
    prepared.data = costs
    return prepared


def plan_from_inputs(
    inputs,
    *,
    source_robot,
    body_radius_m,
    body_clearance_m,
    planner,
    planning_factor=1,
    **planner_options,
):
    """Plan from MAS-6's {name: (global costmap, current pose, goal pose)}.

    Pass planner=cbs_plan and low_level=space_time_a_star to use the exercises.
    The planner receives one prepared map for all root paths and replans.
    """
    if source_robot not in inputs:
        raise ValueError(f"No planning input for source robot {source_robot!r}")
    source = inputs[source_robot][0]
    if source.header.frame_id != "map":
        raise ValueError(
            f"{source_robot} global costmap must use the map frame, got {source.header.frame_id!r}"
        )
    snapshot = prepare_costmap(
        source,
        body_radius_m=body_radius_m,
        body_clearance_m=body_clearance_m,
        planning_factor=planning_factor,
    )
    grid = Grid.from_costmap(snapshot)

    def endpoint(name, role, pose):
        if pose.header.frame_id != grid.frame_id:
            raise ValueError(
                f"{name} {role} must use the {grid.frame_id} frame, got {pose.header.frame_id!r}"
            )
        position = pose.pose.position
        try:
            cell = grid.map_to_cell((position.x, position.y))
        except ValueError as error:
            raise ValueError(f"{name} {role}: {error}") from error
        if not grid.passable(cell):
            raise ValueError(
                f"{name} {role} {cell} is blocked on {source_robot}'s prepared "
                f"costmap (cost {grid.cost(cell)})"
            )
        return cell

    starts, goals = {}, {}
    for name, (_, current, goal) in inputs.items():
        starts[name] = endpoint(name, "start", current)
        goals[name] = endpoint(name, "goal", goal)
    return planner(
        nav2_cost_map=snapshot, starts=starts, goals=goals, **planner_options
    )
