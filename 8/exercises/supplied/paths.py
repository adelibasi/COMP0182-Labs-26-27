"""Supplied path representation, scoring and validation."""

from __future__ import annotations

import math
from itertools import pairwise

from exercises.supplied.constraints import validate_constraints
from exercises.supplied.grid import Cell, Grid

Path = list[Cell]


def position_at(path: Path, step: int) -> Cell:
    """Robots remain at their final cells after arrival."""
    if not path or step < 0:
        raise ValueError("Need a non-empty path and a non-negative step")
    return path[min(step, len(path) - 1)]


def check_separation(step_m, min_separation_m):
    """Check distances in metres. A zero minimum selects point robots."""
    if not math.isfinite(step_m) or step_m <= 0:
        raise ValueError("Cell size must be finite and positive")
    if not math.isfinite(min_separation_m) or min_separation_m < 0:
        raise ValueError("Minimum separation must be finite and non-negative")


def footprints_overlap(distance_m, min_separation_m):
    """Touching at the clearance boundary is allowed."""
    return min_separation_m > 0 and (distance_m == 0 or distance_m < min_separation_m - 1e-10)


def minimum_distance(a0, a1, b0, b1):
    """Closest centre distance during two simultaneous linear moves."""
    offset = tuple(a0[i] - b0[i] for i in range(2))
    change = tuple(a1[i] - a0[i] - b1[i] + b0[i] for i in range(2))
    squared = sum(value * value for value in change)
    fraction = 0.0
    if squared:
        dot = sum(x * v for x, v in zip(offset, change, strict=True))
        fraction = max(0.0, min(1.0, -dot / squared))
    return math.hypot(
        *(x + fraction * v for x, v in zip(offset, change, strict=True))
    )


def path_score(grid: Grid, path: Path) -> tuple[int, int]:
    """Steps first, then entered-cell costs (wait counts as an entry)."""
    if not path:
        raise ValueError("An absent path has no score")
    return len(path) - 1, sum(grid.cost(cell) for cell in path[1:])


def sum_of_costs(paths: dict[str, Path]) -> int:
    """Moves plus waits through each final arrival; no parked padding."""
    return sum(len(path) - 1 for path in paths.values())


def validate_path(
    grid, start, goal, path, *, allow_wait=False, vertices=(), edges=()
):
    """Check output independently of the planner, including parked goals."""
    vertices, edges = tuple(vertices), tuple(edges)
    validate_constraints(grid, vertices, edges)
    if not isinstance(path, list) or not path:
        raise ValueError("Expected a non-empty list of (column, row) cells")
    if path[0] != start or path[-1] != goal:
        raise ValueError(
            f"Expected endpoints {start} and {goal}, got {path[0]} and {path[-1]}"
        )
    for cell in path:
        if not grid.passable(cell):
            raise ValueError(f"Blocked or out-of-bounds cell: {cell}")
    for first, second in pairwise(path):
        if allow_wait and first == second:
            continue
        if second not in grid.neighbours(first):
            raise ValueError(f"Invalid move: {first} -> {second}")
    for item in vertices:
        if position_at(path, item.step) == item.cell:
            raise ValueError(f"Violated vertex constraint: {item}")
    for item in edges:
        move = (position_at(path, item.step - 1), position_at(path, item.step))
        if move == (item.source, item.target):
            raise ValueError(f"Violated edge constraint: {item}")
