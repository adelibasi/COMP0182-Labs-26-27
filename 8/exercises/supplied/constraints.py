"""Supplied records and validation for conflicts and timed constraints."""

from __future__ import annotations

from dataclasses import dataclass

from exercises.supplied.grid import Cell, chebyshev, require_cell


@dataclass(frozen=True)
class VertexConstraint:
    """The robot must not occupy cell at this integer step (including 0)."""

    cell: Cell
    step: int


@dataclass(frozen=True)
class EdgeConstraint:
    """Forbid the directed move source -> target ending at step >= 1."""

    source: Cell
    target: Cell
    step: int


@dataclass(frozen=True)
class Conflict:
    """Collision between a pair of agents in logical time.

    ``agents`` lists the two agent names in sorted order. For a vertex,
    ``cells`` contains the shared cell. An edge swap stores the first
    agent's move. A cross or clearance conflict stores both moves as
    (a0, a1, b0, b1). At step zero each robot is still in its starting
    cell. At later steps the time refers to the arrival tick.
    """

    kind: str
    agents: tuple[str, str]
    step: int
    cells: tuple[Cell, ...]


def validate_conflict(conflict):
    """Check the conflict record before making child constraints."""
    if (
        not isinstance(conflict, Conflict)
        or type(conflict.step) is not int
        or conflict.step < 0
        or not isinstance(conflict.agents, tuple)
        or len(conflict.agents) != 2
        or any(
            not isinstance(name, str) or not name for name in conflict.agents
        )
        or conflict.agents[0] == conflict.agents[1]
        or not isinstance(conflict.cells, tuple)
    ):
        raise ValueError("Invalid conflict record")
    for cell in conflict.cells:
        require_cell(cell)
    if conflict.kind == "vertex" and len(conflict.cells) == 1:
        return
    if (
        conflict.kind == "edge"
        and conflict.step >= 1
        and len(conflict.cells) == 2
        and chebyshev(*conflict.cells) == 1
    ):
        return
    if conflict.kind in ("cross", "clearance") and len(conflict.cells) == 4:
        a0, a1, b0, b1 = conflict.cells
        if conflict.step == 0:
            if conflict.kind == "clearance" and a0 == a1 and b0 == b1:
                return
        elif (conflict.kind == "clearance" or len(set(conflict.cells)) == 4) and (
            chebyshev(a0, a1) <= 1 and chebyshev(b0, b1) <= 1
        ):
            return
    raise ValueError("Expected occupied cells, an edge swap or two simultaneous moves")


def validate_constraints(grid, vertices, edges):
    """Reject malformed constraints instead of silently ignoring them."""
    for item in vertices:
        if (
            not isinstance(item, VertexConstraint)
            or type(item.step) is not int
            or item.step < 0
            or not grid.contains(item.cell)
        ):
            raise ValueError(f"Invalid vertex constraint: {item}")
    for item in edges:
        if (
            not isinstance(item, EdgeConstraint)
            or type(item.step) is not int
            or item.step < 1
            or not grid.contains(item.source)
            or not grid.contains(item.target)
            or grid.step_distance(item.source, item.target) > 1
        ):
            raise ValueError(f"Invalid edge constraint: {item}")


def checked_timed_constraints(grid, vertices, edges):
    """Validate the input sequence and its cells before constructing sets."""
    if any(
        isinstance(items, (str, bytes, dict)) for items in (vertices, edges)
    ):
        raise ValueError("Expected collections of timed constraints")
    try:
        vertices, edges = tuple(vertices), tuple(edges)
    except TypeError as error:
        raise ValueError("Expected iterable timed constraints") from error
    validate_constraints(grid, vertices, edges)
    return frozenset(vertices), frozenset(edges)
