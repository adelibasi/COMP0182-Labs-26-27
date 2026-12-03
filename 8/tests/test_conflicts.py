"""Conflict detection and splitting are student-owned algorithms."""

import os
import unittest

from exercises.supplied.constraints import (
    Conflict,
    EdgeConstraint,
    VertexConstraint,
)

from tests.solver_api import load

DETECT = load("detect_conflict", "conflicts")
requires_clearance = unittest.skipUnless(
    os.environ.get("TEST_CLEARANCE") == "1", "optional exercise: set TEST_CLEARANCE=1",
)


class ConflictTests(unittest.TestCase):
    def test_vertex_requires_the_same_cell(self):
        vertex = load("vertex_conflict", "conflicts")
        self.assertTrue(vertex((0, 0), (0, 0)))
        self.assertFalse(vertex((0, 0), (1, 0)))

    @requires_clearance
    def test_clearance_at_step_zero_and_touching_boundary(self):
        a, b = (0, 0), (1, 0)
        clearance = load("clearance_conflict", "conflicts")
        self.assertTrue(clearance(a, a, b, b, step_m=0.5, min_separation_m=0.6))
        self.assertFalse(clearance(a, a, b, b, step_m=0.6, min_separation_m=0.6))
        paths = {"B": [b], "A": [a]}
        self.assertEqual(
            DETECT(paths, step_m=0.5, min_separation_m=0.6),
            Conflict("clearance", ("A", "B"), 0, (a, a, b, b)),
        )
        self.assertIsNone(DETECT(paths, step_m=0.6, min_separation_m=0.6))

    def test_edge_swap_and_crossing_moves(self):
        edge = load("edge_conflict", "conflicts")
        cross = load("cross_conflict", "conflicts")
        a, b = (0, 0), (1, 0)
        self.assertTrue(edge(a, b, b, a))
        self.assertFalse(edge(a, a, a, a))
        self.assertFalse(edge(a, (1, 1), b, (0, 1)))
        self.assertTrue(cross(a, (1, 1), b, (0, 1)))
        self.assertFalse(cross(a, b, b, a))
        self.assertFalse(cross(a, (1, 1), b, b))

    @requires_clearance
    def test_diagonal_passes_too_close_to_parked_robot(self):
        start, end, parked = (0, 0), (1, 1), (1, 0)
        paths = {"A": [start, end], "B": [parked]}
        self.assertEqual(
            DETECT(paths, step_m=0.5, min_separation_m=0.42),
            Conflict("clearance", ("A", "B"), 1, (start, end, parked, parked)),
        )
        self.assertIsNone(DETECT(paths, step_m=1.0, min_separation_m=0.42))

    def check_first(self, paths, expected):
        with self.subTest(paths=paths, expected=expected):
            self.assertEqual(DETECT(paths, step_m=1.0), expected)

    def test_disjoint_paths(self):
        self.check_first(
            {"A": [(0, 0), (1, 0)], "B": [(0, 1), (1, 1)]},
            None,
        )

    def test_earliest_vertex_conflict(self):
        paths = {
            "B": [(2, 0), (1, 0), (0, 0)],
            "A": [(0, 0), (1, 0), (2, 0)],
        }
        self.check_first(
            paths,
            Conflict("vertex", ("A", "B"), 1, ((1, 0),)),
        )

    def test_edge_swap_uses_arrival_step_and_first_agent_direction(self):
        paths = {"B": [(1, 0), (0, 0)], "A": [(0, 0), (1, 0)]}
        self.check_first(
            paths,
            Conflict("edge", ("A", "B"), 1, ((0, 0), (1, 0))),
        )

    def test_parked_goal_is_occupied(self):
        paths = {
            "A": [(0, 0), (1, 0)],
            "B": [(2, 1), (1, 1), (1, 0), (2, 0)],
        }
        self.check_first(
            paths,
            Conflict("vertex", ("A", "B"), 2, ((1, 0),)),
        )

    def test_shared_start_is_a_step_zero_conflict(self):
        self.check_first(
            {"A": [(0, 0), (1, 0)], "B": [(0, 0), (0, 1)]},
            Conflict("vertex", ("A", "B"), 0, ((0, 0),)),
        )

    def test_earlier_edge_precedes_later_vertex(self):
        paths = {
            "A": [(0, 0), (1, 0), (2, 0)],
            "B": [(1, 0), (0, 0), (0, 1)],
            "C": [(2, 2), (2, 1), (2, 0)],
        }
        self.check_first(
            paths,
            Conflict("edge", ("A", "B"), 1, ((0, 0), (1, 0))),
        )

    def test_vertex_precedes_edge_at_same_arrival(self):
        paths = {
            "A": [(0, 0), (1, 0)],
            "B": [(1, 0), (0, 0)],
            "C": [(0, 2), (1, 2)],
            "D": [(2, 2), (1, 2)],
        }
        self.check_first(
            paths,
            Conflict("vertex", ("C", "D"), 1, ((1, 2),)),
        )

    def test_two_diagonals_cross_between_ticks(self):
        paths = {"A": [(0, 0), (1, 1)], "B": [(1, 0), (0, 1)]}
        with self.subTest(paths=paths, expected="A and B cross during steps 0–1"):
            result = DETECT(paths, step_m=1.0)
            self.assertIsInstance(result, Conflict)
            self.assertEqual((result.agents, result.step), (("A", "B"), 1))
            self.assertEqual(result, Conflict("cross", ("A", "B"), 1, (
                (0, 0), (1, 1), (1, 0), (0, 1),
            )))


class SplitTests(unittest.TestCase):
    @requires_clearance
    def test_close_pass_forbids_the_parked_robots_wait(self):
        moves = ((0, 0), (1, 1), (1, 0), (1, 0))
        self.assertEqual(self.split(Conflict("clearance", ("A", "B"), 3, moves)), (
            ("A", EdgeConstraint((0, 0), (1, 1), 3)),
            ("B", EdgeConstraint((1, 0), (1, 0), 3)),
        ))

    @requires_clearance
    def test_distinct_overlapping_cells_each_get_their_own_rule(self):
        a, b = (0, 1), (1, 1)
        conflict = Conflict("clearance", ("A", "B"), 0, (a, a, b, b))
        self.assertEqual(self.split(conflict), (
            ("A", VertexConstraint(a, 0)), ("B", VertexConstraint(b, 0)),
        ))

    def test_cross_forbids_each_actual_move(self):
        moves = ((0, 0), (1, 1), (1, 0), (0, 1))
        self.assertEqual(self.split(Conflict("cross", ("A", "B"), 3, moves)), (
            ("A", EdgeConstraint((0, 0), (1, 1), 3)),
            ("B", EdgeConstraint((1, 0), (0, 1), 3)),
        ))
        with self.assertRaises(ValueError):
            self.split(Conflict("cross", ("A", "B"), 0, moves))

    def setUp(self):
        self.split = load("conflict_to_constraint", "conflicts")

    def test_vertex_split(self):
        conflict = Conflict("vertex", ("A", "B"), 4, ((1, 2),))
        with self.subTest(conflict=conflict):
            self.assertCountEqual(
                self.split(conflict),
                (
                    ("A", VertexConstraint((1, 2), 4)),
                    ("B", VertexConstraint((1, 2), 4)),
                ),
            )

    def test_edge_split_preserves_each_direction(self):
        conflict = Conflict("edge", ("A", "B"), 3, ((1, 0), (2, 0)))
        with self.subTest(conflict=conflict):
            self.assertCountEqual(
                self.split(conflict),
                (
                    ("A", EdgeConstraint((1, 0), (2, 0), 3)),
                    ("B", EdgeConstraint((2, 0), (1, 0), 3)),
                ),
            )


if __name__ == "__main__":
    unittest.main()
