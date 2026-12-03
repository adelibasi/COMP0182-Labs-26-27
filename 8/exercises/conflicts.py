"""Find a collision in a candidate schedule and give CBS two ways to avoid it."""

from __future__ import annotations

from exercises.supplied.constraints import (
    Conflict, EdgeConstraint, VertexConstraint, validate_conflict,
)
from exercises.supplied.grid import Cell
from exercises.supplied.paths import Path, check_separation

AgentRule = tuple[str, VertexConstraint | EdgeConstraint]


def vertex_conflict(a: Cell, b: Cell) -> bool:
    """Are the robots in the same cell at this step?"""
    raise NotImplementedError("Complete vertex_conflict in conflicts.py")


def edge_conflict(a0: Cell, a1: Cell, b0: Cell, b1: Cell) -> bool:
    """Do the robots swap two different cells in one step?"""
    raise NotImplementedError("Complete edge_conflict in conflicts.py")


def cross_conflict(a0: Cell, a1: Cell, b0: Cell, b1: Cell) -> bool:
    """Do two moves with four distinct endpoints meet between steps?

    Imagine two robots taking opposite diagonals across one square. Their
    cells differ at both ends, but both reach the centre halfway through.
    Use minimum_distance from exercises.supplied.paths to measure how close
    the two centres come, in cells.
    """
    raise NotImplementedError("Complete cross_conflict in conflicts.py")


def clearance_conflict(
    a0: Cell, a1: Cell, b0: Cell, b1: Cell, *, step_m: float, min_separation_m: float,
) -> bool:
    """Optional exercise. Do the robots come closer than the required distance?

    One robot can turn out of a cell as another approaches it. Their centres
    may miss each other while their bodies overlap. Convert minimum_distance
    to metres using step_m. A parked robot's move starts and ends in one cell.
    Touching the specified boundary is allowed.
    """
    raise NotImplementedError("Complete clearance_conflict in conflicts.py")


def detect_conflict(
    paths: dict[str, Path], *, step_m: float, min_separation_m: float = 0.0,
) -> Conflict | None:
    """Find one conflict in the schedule, or return None if the paths are clear.

    Start at step zero. Compare each pair in name order through the longest
    path. Use position_at from exercises.supplied.paths to include robots
    parked at their goals. Check all shared cells first, then the moves for a
    swap or crossing. Only check clearance when min_separation_m is positive.
    One conflict is enough for CBS to branch.
    """
    check_separation(step_m, min_separation_m)
    raise NotImplementedError("Complete detect_conflict in conflicts.py")


def conflict_to_constraint(conflict: Conflict) -> tuple[AgentRule, AgentRule]:
    """Return two alternatives. Each child applies just one of them.

    If A and B both reach the centre cell at step 1, forbid A from that
    cell in one child and B in the other. For a swap, crossing or close
    pass during a move, forbid each robot's own directed move in its child.
    At step zero, forbid each robot's starting cell instead.
    """
    validate_conflict(conflict)
    raise NotImplementedError("Complete conflict_to_constraint in conflicts.py")
