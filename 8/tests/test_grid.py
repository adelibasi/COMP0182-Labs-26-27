"""Native Nav2 grid geometry and the four-connected teaching fixture."""

import math
import unittest
from types import SimpleNamespace

from exercises.supplied.constraints import Conflict, EdgeConstraint, validate_conflict
from exercises.supplied.grid import Grid
from exercises.supplied.paths import path_score, validate_path


def native_costmap(costs=(0,) * 9):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id="map"),
        metadata=SimpleNamespace(
            size_x=3,
            size_y=len(costs) // 3,
            resolution=0.05,
            origin=SimpleNamespace(
                position=SimpleNamespace(x=-5.75, y=2.25, z=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            ),
        ),
        data=costs,
    )


class GridTests(unittest.TestCase):
    def test_native_metric_round_trip(self):
        raw = native_costmap((0,) * 6)
        grid = Grid.from_costmap(raw)
        export = grid.as_costmap()
        self.assertEqual(export.header, raw.header)
        self.assertEqual(export.metadata, raw.metadata)
        self.assertEqual(Grid.from_costmap(export), grid)
        self.assertEqual(grid.cell_to_map((2, 1)), (-5.625, 2.325))
        for y in range(2):
            for x in range(3):
                self.assertEqual(grid.map_to_cell(grid.cell_to_map((x, y))), (x, y))

    def test_reject_rotated_native_origin(self):
        raw = native_costmap()
        raw.metadata.origin.orientation.z = math.sin(0.2)
        raw.metadata.origin.orientation.w = math.cos(0.2)
        with self.assertRaisesRegex(ValueError, "axis-aligned"):
            Grid.from_costmap(raw)

    def test_half_open_map_bounds_and_internal_edges(self):
        grid = Grid.from_costmap(native_costmap((0,) * 6))
        left, bottom = -5.75, 2.25
        right, top = left + 3 * 0.05, bottom + 2 * 0.05

        def below(value):
            return math.nextafter(value, -math.inf)

        self.assertEqual(grid.map_to_cell((left, bottom)), (0, 0))
        self.assertEqual(grid.map_to_cell((below(right), below(top))), (2, 1))
        edge = left + 0.05
        self.assertEqual(grid.map_to_cell((below(edge), bottom)), (0, 0))
        self.assertEqual(grid.map_to_cell((edge, bottom)), (1, 0))
        for point in (
            (below(left), bottom),
            (left, below(bottom)),
            (right, bottom),
            (left, top),
            (math.nan, bottom),
        ):
            with self.subTest(point=point), self.assertRaises(ValueError):
                grid.map_to_cell(point)
        for cell in ((-1, 0), (0, -1), (3, 0), (0, 2)):
            with self.subTest(cell=cell), self.assertRaises(ValueError):
                grid.cell_to_map(cell)

    def test_diagonals_and_blocked_corners(self):
        start = (1, 1)
        for dx, dy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            goal = (1 + dx, 1 + dy)
            grid = Grid.from_costmap(native_costmap())
            self.assertIn(goal, grid.neighbours(start))
            validate_path(grid, start, goal, [start, goal])
            for x, y in ((1 + dx, 1), (1, 1 + dy), goal):
                for blocked in (253, 254, 255):
                    with self.subTest(goal=goal, cell=(x, y), cost=blocked):
                        costs = [0] * 9
                        costs[3 * y + x] = blocked
                        grid = Grid.from_costmap(native_costmap(costs))
                        self.assertNotIn(goal, grid.neighbours(start))
                        with self.assertRaises(ValueError):
                            validate_path(grid, start, goal, [start, goal])

    def test_wait_and_directed_diagonal_constraint(self):
        grid = Grid.from_costmap(native_costmap((7, 0, 0, 0, 3, 0)))
        start, goal = (0, 0), (1, 1)
        path = [start, start, goal]
        self.assertNotIn(start, grid.neighbours(start))
        with self.assertRaises(ValueError):
            validate_path(grid, start, goal, path)
        edge = EdgeConstraint(start, goal, 1)
        validate_conflict(Conflict("edge", ("A", "B"), 1, (start, goal)))
        validate_path(grid, start, goal, path, allow_wait=True, edges=(edge,))
        self.assertEqual(path_score(grid, path), (2, 10))
        with self.assertRaisesRegex(ValueError, "Violated edge"):
            validate_path(grid, start, goal, [start, goal], edges=(edge,))

    def test_native_unit_step_distance(self):
        grid = Grid.from_costmap(native_costmap())
        self.assertEqual(grid.step_distance((2, 2), (0, 1)), 2)
        self.assertEqual(grid.step_distance((2, 1), (2, 1)), 0)

    def test_teaching_graph_preserves_order_metric_and_four_moves(self):
        from scripts.planning_case import load_case

        case = load_case()
        grid = Grid.from_costmap(case.costmap())
        self.assertEqual(grid, case.grid)
        self.assertEqual(grid.resolution, 0.5)
        self.assertEqual(grid.cell_to_map((0, 0)), (-5.5, -4.2))
        centre = (9, 9)
        self.assertEqual(grid.map_to_cell(grid.cell_to_map(centre)), centre)
        self.assertEqual(grid.neighbours(centre), [(10, 9), (8, 9), (9, 10), (9, 8)])
        self.assertEqual(grid.step_distance(centre, (10, 10)), 2)
        with self.assertRaises(ValueError):
            validate_path(grid, centre, (10, 10), [centre, (10, 10)])

    def test_lab6_index_only_fixture(self):
        raw = SimpleNamespace(
            metadata=SimpleNamespace(size_x=2, size_y=2), data=[0] * 4
        )
        grid = Grid.from_costmap(raw)
        self.assertEqual(grid.neighbours((0, 0)), [(1, 0), (0, 1)])
