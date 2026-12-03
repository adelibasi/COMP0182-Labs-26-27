"""Named maps for the student’s space-time A* planner."""

import json
import unittest
from pathlib import Path

from exercises.supplied.constraints import EdgeConstraint, VertexConstraint
from exercises.supplied.grid import Grid
from exercises.supplied.paths import path_score, validate_path

from tests.solver_api import load
from tests.test_grid import native_costmap

PLAN = load("space_time_a_star", "space_time_astar")


class SpaceTimeTests(unittest.TestCase):
    def check_route(
        self, grid, start, goal, score, vertices=(), edges=(), costmap=None
    ):
        with self.subTest(
            start=start, goal=goal, vertices=vertices, edges=edges, expected_score=score
        ):
            path = PLAN(
                nav2_cost_map=grid.as_costmap() if costmap is None else costmap,
                start_point=start,
                goal_point=goal,
                vertex_constraints=vertices,
                edge_constraints=edges,
            )
            with self.subTest(returned=path):
                validate_path(
                    grid,
                    start,
                    goal,
                    path,
                    allow_wait=True,
                    vertices=vertices,
                    edges=edges,
                )
                self.assertEqual(path_score(grid, path), score)

    def test_an_open_corridor(self):
        self.check_route(Grid(3, 1, (0, 0, 0)), (0, 0), (2, 0), (2, 0))

    def test_wait_for_vertex_constraint(self):
        vertices = (VertexConstraint((1, 0), 1),)
        self.check_route(
            Grid(3, 1, (0, 0, 0)),
            (0, 0),
            (2, 0),
            (3, 0),
            vertices,
        )

    def test_directed_edge_and_reverse(self):
        grid = Grid(2, 1, (0, 0))
        edges = (EdgeConstraint((0, 0), (1, 0), 1),)
        self.check_route(grid, (0, 0), (1, 0), (2, 0), edges=edges)
        self.check_route(grid, (1, 0), (0, 0), (1, 0), edges=edges)

    def test_goal_occupied_in_future(self):
        vertices = (VertexConstraint((1, 0), 3),)
        self.check_route(
            Grid(2, 1, (0, 0)),
            (0, 0),
            (1, 0),
            (4, 0),
            vertices,
        )

    def test_goal_wait_edge_in_future(self):
        edges = (EdgeConstraint((1, 0), (1, 0), 3),)
        self.check_route(
            Grid(2, 1, (0, 0)),
            (0, 0),
            (1, 0),
            (3, 0),
            edges=edges,
        )

    def test_start_at_goal_with_future_constraint(self):
        vertices = (VertexConstraint((0, 0), 2),)
        self.check_route(
            Grid(2, 1, (0, 0)),
            (0, 0),
            (0, 0),
            (3, 0),
            vertices,
        )

    def test_lab7_costmap_detour(self):
        """Find a 20-step detour around the inflated Lab 7 arena wall."""
        fixture = Path(__file__).with_name("fixtures") / "lab7_global_costmap.json"
        snapshot = json.loads(fixture.read_text())
        rows = snapshot["rows_bottom_first"]
        grid = Grid(
            len(rows[0]), len(rows), tuple(cost for row in rows for cost in row)
        )
        costmap = grid.as_costmap(snapshot["resolution"], snapshot["origin"])
        costmap.header.frame_id = snapshot["frame"]
        self.check_route(grid, (1, 5), (13, 5), (20, 3708), costmap=costmap)

    def test_cost_tie_break(self):
        grid = Grid(3, 2, (0, 200, 0, 0, 0, 0))
        self.check_route(grid, (0, 0), (2, 1), (3, 0))

    def test_native_diagonals_avoid_costly_centre_in_two_steps(self):
        raw = native_costmap((0, 0, 0, 0, 200, 0, 0, 0, 0))
        self.check_route(Grid.from_costmap(raw), (0, 1), (2, 1), (2, 0), costmap=raw)

    def test_wait_has_entered_cell_cost(self):
        vertices = (VertexConstraint((1, 0), 1),)
        self.check_route(
            Grid(2, 1, (7, 3)),
            (0, 0),
            (1, 0),
            (2, 10),
            vertices,
        )

    def test_blocked_and_unknown_cells(self):
        for value in (253, 254, 255):
            with self.subTest(value=value):
                grid = Grid(3, 2, (0, value, 0, 0, 0, 0))
                self.check_route(grid, (0, 0), (2, 0), (4, 0))

    def test_no_route(self):
        self.assertEqual(
            PLAN(
                nav2_cost_map=Grid(3, 1, (0, 254, 0)).as_costmap(),
                start_point=(0, 0),
                goal_point=(2, 0),
            ),
            [],
        )

    def test_forbidden_start_at_zero(self):
        self.assertEqual(
            PLAN(
                nav2_cost_map=Grid(2, 1, (0, 0)).as_costmap(),
                start_point=(0, 0),
                goal_point=(1, 0),
                vertex_constraints=(VertexConstraint((0, 0), 0),),
            ),
            [],
        )

    def test_start_at_goal(self):
        self.check_route(Grid(1, 1, (0,)), (0, 0), (0, 0), (0, 0))

    def test_future_constraint_can_make_single_cell_infeasible(self):
        self.assertEqual(
            PLAN(
                nav2_cost_map=Grid(1, 1, (0,)).as_costmap(),
                start_point=(0, 0),
                goal_point=(0, 0),
                edge_constraints=(EdgeConstraint((0, 0), (0, 0), 3),),
            ),
            [],
        )


class PlannerInputTests(unittest.TestCase):
    def test_malformed_inputs_raise_value_error(self):
        inputs = {
            "nav2_cost_map": Grid(2, 1, (0, 0)).as_costmap(),
            "start_point": (0, 0),
            "goal_point": (1, 0),
        }
        for change in (
            {"start_point": [0, 0]},
            {"goal_point": (False, 0)},
            {"nav2_cost_map": object()},
            {"vertex_constraints": (VertexConstraint([0, 0], 1),)},
            {"edge_constraints": (EdgeConstraint((0, 0), None, 1),)},
            {"vertex_constraints": None},
        ):
            with self.subTest(change=change), self.assertRaises(ValueError):
                PLAN(**{**inputs, **change})

    def test_reject_malformed_constraint(self):
        with self.assertRaises(ValueError):
            PLAN(
                nav2_cost_map=Grid(2, 1, (0, 0)).as_costmap(),
                start_point=(0, 0),
                goal_point=(1, 0),
                edge_constraints=(EdgeConstraint((0, 0), (1, 0), 0),),
            )


if __name__ == "__main__":
    unittest.main()
