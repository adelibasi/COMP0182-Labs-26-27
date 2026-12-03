"""Load the Task 2 planning grid and student endpoints from the local map."""

import math
from dataclasses import dataclass
from pathlib import Path

import cv2
import yaml
from exercises.supplied.grid import Cell, Grid, planar_origin

LAB = Path(__file__).resolve().parents[1]
DEFAULT_MAP = LAB / "maps/arena.yaml"
DEFAULT_CASE = LAB / "config/endpoints.yaml"
CELL_SIZE_M = 0.5


@dataclass(frozen=True)
class Robot:
    start: Cell
    goal: Cell


@dataclass
class PlanningCase:
    grid: Grid
    origin: tuple[float, float]
    robots: dict[str, Robot]

    def costmap(self):
        costmap = self.grid.as_costmap(CELL_SIZE_M, self.origin)
        costmap.header.frame_id = "map"
        return costmap


def load_case(map_file=DEFAULT_MAP, case_file=DEFAULT_CASE):
    """A coarse cell is traversable only when every source pixel is free."""
    map_file = Path(map_file)
    meta = yaml.safe_load(map_file.read_text())
    ox, oy, yaw = meta["origin"]
    if meta["mode"] != "trinary" or yaw != 0:
        raise ValueError("Task 2 requires an axis-aligned trinary map")
    resolution = meta["resolution"]
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError("Map resolution must be positive")
    block = round(CELL_SIZE_M / resolution)
    if block < 1 or not math.isclose(block * resolution, CELL_SIZE_M):
        raise ValueError(
            "Planning cells must contain a whole number of map pixels"
        )

    image_path = map_file.parent / meta["image"]
    image = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise ValueError(f"Cannot read map image: {image_path}")
    # PGM rows start at the top. Map cell (0, 0) is at the lower left.
    pixels = image[::-1]
    occupancy = pixels if meta["negate"] else 255 - pixels
    free = occupancy / 255.0 < meta["free_thresh"]
    height, width = (n // block for n in free.shape)
    # Partial blocks at the upper and right edges lie outside the planning grid.
    blocks = free[: height * block, : width * block].reshape(
        height, block, width, block
    )
    costs = tuple(
        0 if clear else 254 for clear in blocks.all(axis=(1, 3)).flat
    )
    grid = Grid(
        width, height, costs,
        resolution=CELL_SIZE_M, origin=planar_origin(ox, oy), frame_id="map",
    )

    endpoints = yaml.safe_load(Path(case_file).read_text())
    if not isinstance(endpoints, dict) or set(endpoints) != {"A", "B"}:
        raise ValueError("Choose endpoints for exactly robots A and B.")

    robots = {}
    for name, entry in sorted(endpoints.items()):
        if not isinstance(entry, dict) or set(entry) != {"start", "goal"}:
            raise ValueError(f"Robot {name} needs a start and a goal.")
        for role, cell in entry.items():
            if (
                not isinstance(cell, list)
                or len(cell) != 2
                or not grid.passable(tuple(cell))
            ):
                raise ValueError(f"Robot {name}: {role} must be a free cell.")
        robots[name] = Robot(tuple(entry["start"]), tuple(entry["goal"]))

    for role in ("start", "goal"):
        if getattr(robots["A"], role) == getattr(robots["B"], role):
            raise ValueError(f"Robots must have distinct {role} cells.")

    return PlanningCase(grid, (ox, oy), robots)


def print_case(scenario):
    """Show the coarse map and the selected start and goal pairs."""
    grid = scenario.grid
    starts = {robot.start: name for name, robot in scenario.robots.items()}
    print("Arena map (# = blocked, A and B = starts)")
    for y in reversed(range(grid.height)):
        row = []
        for x in range(grid.width):
            cell = (x, y)
            symbol = "." if grid.passable(cell) else "#"
            row.append(starts.get(cell, symbol))
        print(f"{y:2} " + "".join(f"{symbol:>3}" for symbol in row))
    print("   " + "".join(f"{x:3}" for x in range(grid.width)))
    for name, robot in scenario.robots.items():
        print(f"Robot {name}: {robot.start} -> {robot.goal}")
