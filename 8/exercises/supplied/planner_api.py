"""Supplied input checks, low-level planner calls and search limits."""

from exercises.supplied.paths import validate_path


class SearchLimitReached(RuntimeError):
    """The CBS budget was exhausted; infeasibility has NOT been proved."""


def plan_agent(low_level, costmap, grid, start, goal, vertices=(), edges=()):
    """Call the selected planner and independently check a non-empty route."""
    vertices, edges = tuple(vertices), tuple(edges)
    path = low_level(
        nav2_cost_map=costmap,
        start_point=start,
        goal_point=goal,
        vertex_constraints=vertices,
        edge_constraints=edges,
    )
    if path != []:
        validate_path(
            grid,
            start,
            goal,
            path,
            allow_wait=True,
            vertices=vertices,
            edges=edges,
        )
    return path


def validate_problem(grid, starts, goals, max_expansions):
    """Check the CBS inputs before starting the search."""
    if type(max_expansions) is not int or max_expansions < 1:
        raise ValueError("max_expansions must be a positive integer")
    if (
        not isinstance(starts, dict)
        or not isinstance(goals, dict)
        or not starts
        or starts.keys() != goals.keys()
        or any(not isinstance(name, str) or not name for name in starts)
    ):
        raise ValueError(
            "Starts and goals need the same non-empty agent names"
        )
    for endpoints in (starts, goals):
        if any(
            not isinstance(cell, tuple)
            or len(cell) != 2
            or not grid.passable(cell)
            for cell in endpoints.values()
        ):
            raise ValueError("Endpoints must be traversable cell tuples")
        if len(set(endpoints.values())) != len(endpoints):
            raise ValueError("Starts and goals must each be distinct")
