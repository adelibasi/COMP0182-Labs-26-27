import unittest
from array import array
from copy import deepcopy

from exercises.supplied.costmap import prepare_costmap
from exercises.supplied.grid import Grid


def snapshot(cells=(), *, width=27, height=25):
    costmap = Grid(width, height, (0,) * (width * height)).as_costmap(
        resolution=0.05, origin=(-1.75, 2.25)
    )
    costmap.header.frame_id = "map"
    costmap.data = array("B", costmap.data)
    for x, y, cost in cells:
        costmap.data[y * width + x] = cost
    return costmap


def prepare(costmap, half_width=0.13, clearance=0.02, **options):
    return prepare_costmap(
        costmap, body_radius_m=half_width, body_clearance_m=clearance, **options
    )


class CostmapTests(unittest.TestCase):
    def test_planning_factors_preserve_costs_and_map_extent(self):
        raw = snapshot(
            [(6, 6, 7), (7, 7, 107), (12, 7, 253), (22, 9, 254), (10, 19, 255)],
            width=32,
            height=26,
        )
        original = deepcopy(raw)
        self.assertEqual(prepare(raw), prepare(raw, planning_factor=1))
        coarse = prepare(raw, planning_factor=2)
        grid = Grid.from_costmap(coarse)
        self.assertEqual((grid.width, grid.height, grid.resolution), (16, 13, 0.1))
        self.assertEqual(coarse.header, raw.header)
        self.assertEqual(coarse.metadata.origin, raw.metadata.origin)
        cells = [(3, 3), (6, 3), (11, 4), (5, 9)]
        self.assertEqual([grid.cost(c) for c in cells], [107, 253, 254, 255])
        self.assertEqual(grid.cost((9, 4)), 253)  # Native clearance around (22, 9).
        self.assertEqual(grid.cost((7, 3)), 0)  # Beside an existing inflated cell.
        self.assertEqual(raw, original)

    def test_invalid_planning_factor_and_incomplete_blocks(self):
        for factor in (0, 3, True, 2.0, "2"):
            with (
                self.subTest(factor=factor),
                self.assertRaisesRegex(ValueError, "integer 1 or 2"),
            ):
                prepare(snapshot(), planning_factor=factor)
        for width, height in ((27, 26), (28, 25)):
            with (
                self.subTest(size=(width, height)),
                self.assertRaisesRegex(ValueError, "even width and height"),
            ):
                prepare(snapshot(width=width, height=height), planning_factor=2)

    def test_lethal_and_unknown_are_clearance_sources(self):
        for cost in (254, 255):
            with self.subTest(cost=cost):
                raw = snapshot([(12, 12, cost)])
                grid = Grid.from_costmap(prepare(raw))
                self.assertEqual(grid.cost((12, 12)), cost)
                self.assertFalse(grid.passable((13, 12)))
                self.assertTrue(grid.passable((18, 12)))

    def test_inflated_and_graded_costs_and_snapshot_copy(self):
        raw = snapshot([(11, 12, 253), (12, 12, 252), (13, 12, 37)])
        original = deepcopy(raw)
        prepared = prepare(raw)
        grid = Grid.from_costmap(prepared)
        self.assertFalse(grid.passable((11, 12)))
        self.assertEqual(grid.cost((12, 12)), 252)
        self.assertEqual(grid.cost((13, 12)), 37)
        self.assertEqual(prepared.metadata, original.metadata)
        self.assertEqual(prepared.header, original.header)
        self.assertEqual(raw, original)

    def test_square_corners_and_swept_diagonal(self):
        raw = snapshot([(12, 12, 254)])
        grid = Grid.from_costmap(prepare(raw))
        # The obstacle centre is 0.224 m away, its near corner only 0.190 m.
        self.assertFalse(grid.passable((16, 14)))
        # Both endpoint centres clear the obstacle square. Halfway between
        # them the rotating square's circumscribed circle touches its corner.
        self.assertFalse(grid.passable((16, 15)))
        self.assertFalse(grid.passable((15, 16)))
        self.assertTrue(grid.passable((16, 17)))
        smaller = Grid.from_costmap(prepare(raw, half_width=0.10))
        self.assertTrue(smaller.passable((16, 15)))

    def test_map_boundaries(self):
        grid = Grid.from_costmap(prepare(snapshot()))
        for cell in ((4, 12), (22, 12), (13, 4), (13, 20)):
            self.assertFalse(grid.passable(cell))
        for cell in ((5, 12), (21, 12), (13, 5), (13, 19)):
            self.assertTrue(grid.passable(cell))

    def test_narrow_passages(self):
        for gap, open_columns in ((8, []), (10, []), (11, [12])):
            with self.subTest(free_width_m=gap * 0.05):
                right_wall = 6 + gap + 1
                raw = snapshot((x, y, 254) for y in range(25) for x in (6, right_wall))
                grid = Grid.from_costmap(prepare(raw))
                for y in range(5, 20):
                    self.assertEqual(
                        [x for x in range(7, right_wall) if grid.passable((x, y))],
                        open_columns,
                    )
