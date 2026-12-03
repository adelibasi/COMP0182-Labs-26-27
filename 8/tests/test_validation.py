"""Check the supplied schedule judge with fixed outputs."""

import unittest

from schedule_io import validate_clearance


class ClearanceTests(unittest.TestCase):
    def test_crossing_inside_an_interval(self):
        paths = {"A": [(0, 0), (1, 1)], "B": [(1, 0), (0, 1)]}
        with self.assertRaisesRegex(ValueError, "Crossing at steps 0–1"):
            validate_clearance(paths, step_m=1.0, radius=0.21)

    def test_footprints_during_a_turn(self):
        paths = {"A": [(0, 0), (1, 0)], "B": [(1, 0), (1, 1)]}
        with self.assertRaisesRegex(ValueError, "Insufficient footprint clearance"):
            validate_clearance(paths, step_m=0.5, radius=0.21)
        validate_clearance(paths, step_m=1.0, radius=0.21)

    def test_collision_with_a_parked_third_robot(self):
        paths = {"A": [(0, 0)], "B": [(2, 1), (2, 0)], "C": [(2, 0)]}
        with self.assertRaisesRegex(ValueError, "B and C at"):
            validate_clearance(paths, step_m=1.0, radius=0.21)
