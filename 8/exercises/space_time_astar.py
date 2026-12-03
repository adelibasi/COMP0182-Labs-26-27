"""Adapt your Lab 6 A* planner to include time and waiting."""

from __future__ import annotations

from typing import TYPE_CHECKING

from exercises.supplied.constraints import (
    EdgeConstraint,
    VertexConstraint,
    checked_timed_constraints,
)
from exercises.supplied.grid import Cell, checked_grid, require_cell

if TYPE_CHECKING:
    from nav2_msgs.msg import Costmap


def space_time_a_star(
    *,
    nav2_cost_map: Costmap,
    start_point: Cell,
    goal_point: Cell,
    vertex_constraints: tuple[VertexConstraint, ...] = (),
    edge_constraints: tuple[EdgeConstraint, ...] = (),
) -> list[Cell]:
    """Adapt your Lab 6 A* to plan a route for one robot that can move or wait.

    Imagine a corridor A -- B -- C. Your robot starts at A at step 0.
    Another robot will occupy B at step 1, so [A, B, C] would cause a
    collision. A valid route is [A, A, B, C]. Your robot waits at A for
    one step, enters B at step 2 and reaches C at step 3.

    In Lab 6 you kept the best cost for each cell. That would discard the
    wait at A. Here, (A, 0) and (A, 1) are different search states because
    moving to B is legal on the second visit.

    CBS gives you the constraints for this robot. A vertex constraint
    forbids occupying a cell at a given step, as with B at step 1 above.
    An edge constraint forbids a particular move at its arrival step.
    For example, blocking B to A at step 2 still allows A to B at step 2.
    Blocking A to A at a step forbids waiting there on that step.

    Find the route with the fewest steps. Moving one cell, even diagonally,
    takes one step. Waiting also takes one step. Between equally short
    routes, choose the one with the lowest total cell cost. Start the sum
    at zero. After each move or wait, add the cost of the cell the robot
    now occupies. Return [] if there is no valid route.
    """
    grid = checked_grid(nav2_cost_map)
    require_cell(start_point)
    require_cell(goal_point)
    vertices, edges = checked_timed_constraints(
        grid, vertex_constraints, edge_constraints
    )
    if not grid.passable(start_point) or not grid.passable(goal_point):
        return []
    if VertexConstraint(start_point, 0) in vertices:
        return []

    # use (cell, step) in your Lab 6 queue, best costs and predecessors
    # choose a heuristic that never overestimates the steps left to the goal

    # try each cell in grid.neighbours(cell) and a wait at the current cell
    # check both kinds of constraint at the arrival step
    # after the last constraint, a route can reach the goal without revisiting cells
    # search through last_constraint_step + grid.free_count - 1, using 0 for
    # last_constraint_step if there are no constraints

    # the robot stays at its final goal, so check that every later wait is legal
    # follow the predecessors back and return the cells in order, including waits
    raise NotImplementedError("Implement space_time_a_star in exercises/space_time_astar.py")
