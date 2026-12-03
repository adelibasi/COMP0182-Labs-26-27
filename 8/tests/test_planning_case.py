"""Check the conversion from top-first map pixels to bottom-first cells."""

import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from planning_case import load_case


class PlanningMapTests(unittest.TestCase):
    def test_only_complete_free_blocks_are_traversable(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "map.pgm").write_text(
                "P2\n7 5\n255\n"
                "0   0   0   0   0   0   0\n"  # partial top row
                "254 254 254 254 254 254 0\n"
                "254 254 205 254 254 254 0\n"  # unknown pixel
                "254 254 254 254 254 254 0\n"
                "0   254 254 254 254 254 0\n"  # occupied pixel
            )
            (root / "map.yaml").write_text(
                "image: map.pgm\nmode: trinary\nresolution: 0.25\n"
                "origin: [-1.5, 3.0, 0]\nnegate: 0\n"
                "occupied_thresh: 0.65\nfree_thresh: 0.196\n"
            )
            (root / "endpoints.yaml").write_text(
                "A: {start: [1, 0], goal: [0, 1]}\n"
                "B: {start: [0, 1], goal: [1, 0]}\n"
            )
            case = load_case(root / "map.yaml", root / "endpoints.yaml")

        self.assertEqual((case.grid.width, case.grid.height), (3, 2))
        self.assertEqual(case.grid.costs, (254, 0, 0, 0, 254, 0))
        costmap = case.costmap()
        self.assertEqual(costmap.header.frame_id, "map")
        self.assertEqual(costmap.metadata.resolution, 0.5)
        origin = costmap.metadata.origin.position
        self.assertEqual((origin.x, origin.y), (-1.5, 3.0))
        self.assertEqual(costmap.data, list(case.grid.costs))
