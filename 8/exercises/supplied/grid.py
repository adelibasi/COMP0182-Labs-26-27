"""Supplied grid, cell coordinates and costmap operations."""

from __future__ import annotations

import math
from copy import deepcopy
from dataclasses import dataclass, field
from types import SimpleNamespace

Cell = tuple[int, int]


def planar_origin(x=0.0, y=0.0):
    """Build the lower-left origin pose for an offline costmap."""
    return SimpleNamespace(
        position=SimpleNamespace(x=x, y=y, z=0.0),
        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
    )


@dataclass(frozen=True)
class Grid:
    """Read the same bottom-row-first costmap layout as Lab 6."""

    width: int
    height: int
    costs: tuple[int, ...]
    resolution: float = 1.0
    origin: object = field(default_factory=planar_origin, hash=False)
    frame_id: str = "planning_grid"
    allow_diagonals: bool = False

    @classmethod
    def from_costmap(cls, costmap):
        meta = costmap.metadata
        width, height = meta.size_x, meta.size_y
        data = tuple(costmap.data)
        if (
            type(width) is not int
            or type(height) is not int
            or width < 1
            or height < 1
            or len(data) != width * height
            or any(type(c) is not int or not 0 <= c <= 255 for c in data)
        ):
            raise ValueError("Invalid costmap dimensions or cell costs")
        # Lab 6's index-only test fixtures supply dimensions and costs alone.
        if (
            not hasattr(costmap, "header")
            and not hasattr(meta, "resolution")
            and not hasattr(meta, "origin")
        ):
            return cls(width, height, data)
        if not math.isfinite(meta.resolution) or meta.resolution <= 0:
            raise ValueError("Costmap resolution must be finite and positive")
        position = meta.origin.position
        if not all(math.isfinite(v) for v in (position.x, position.y)):
            raise ValueError("Non-finite costmap origin")
        rotation = getattr(meta.origin, "orientation", None)
        if rotation is not None and (
            (rotation.x, rotation.y, rotation.z) != (0, 0, 0) or abs(rotation.w) != 1
        ):
            raise ValueError("Expected an axis-aligned Nav2 costmap")
        return cls(
            width,
            height,
            data,
            resolution=meta.resolution,
            origin=deepcopy(meta.origin),
            frame_id=costmap.header.frame_id,
            # Native Nav2 messages have no movement policy. Offline fixtures
            # carry their explicit policy through the same planner interface.
            allow_diagonals=getattr(costmap, "allow_diagonals", True),
        )

    def map_to_cell(self, point: tuple[float, float]) -> Cell:
        """Locate a metric point in this grid's frame, using half-open cells."""

        def index(value, origin, size):
            if not origin <= value < origin + size * self.resolution:
                raise ValueError(f"Point outside grid in {self.frame_id}: {point}")
            cell = math.floor((value - origin) / self.resolution)
            # Subtraction can round a point across an edge at non-zero origins.
            if value < origin + cell * self.resolution:
                return cell - 1
            if value >= origin + (cell + 1) * self.resolution:
                return cell + 1
            return cell

        x, y = point
        position = self.origin.position
        return index(x, position.x, self.width), index(y, position.y, self.height)

    def cell_to_map(self, cell: Cell) -> tuple[float, float]:
        """Return the robot-centre position in metres in this grid's frame."""
        if not self.contains(cell):
            raise ValueError(f"Cell outside grid: {cell}")
        x, y = cell
        position = self.origin.position
        return (
            position.x + (x + 0.5) * self.resolution,
            position.y + (y + 0.5) * self.resolution,
        )

    def contains(self, cell: Cell) -> bool:
        """Return whether a cell is an integer pair inside the grid."""
        if not isinstance(cell, tuple) or len(cell) != 2:
            return False
        x, y = cell
        return (
            type(x) is int
            and type(y) is int
            and 0 <= x < self.width
            and 0 <= y < self.height
        )

    def cost(self, cell: Cell) -> int:
        """Return its Nav2-style entered-cell cost."""
        if not self.contains(cell):
            raise ValueError(f"Cell outside grid: {cell}")
        x, y = cell
        return self.costs[y * self.width + x]

    def passable(self, cell: Cell) -> bool:
        """Costs 253, 254 and 255 are not traversable."""
        return self.contains(cell) and self.costs[cell[1] * self.width + cell[0]] < 253

    def neighbours(self, cell: Cell) -> list[Cell]:
        """Return legal moves in deterministic order, excluding wait."""
        if not self.passable(cell):
            return []
        x, y = cell
        adjacent = [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)]
        if self.allow_diagonals:
            for dx, dy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
                if self.passable((x + dx, y)) and self.passable((x, y + dy)):
                    adjacent.append((x + dx, y + dy))
        return [other for other in adjacent if self.passable(other)]

    def step_distance(self, first: Cell, second: Cell) -> int:
        """Obstacle-free unit steps: Chebyshev on native grids, Manhattan on fixtures."""
        if self.allow_diagonals:
            return chebyshev(first, second)
        return manhattan(first, second)

    @property
    def free_count(self) -> int:
        return sum(cost < 253 for cost in self.costs)

    def as_costmap(self, resolution=None, origin=None):
        """Construct the duck-typed costmap used in Lab 6 offline tests."""
        origin_pose = deepcopy(self.origin) if origin is None else planar_origin(*origin)
        return SimpleNamespace(
            header=SimpleNamespace(frame_id=self.frame_id),
            metadata=SimpleNamespace(
                size_x=self.width,
                size_y=self.height,
                resolution=self.resolution if resolution is None else resolution,
                origin=origin_pose,
            ),
            data=list(self.costs),
            allow_diagonals=self.allow_diagonals,
        )


def checked_grid(costmap):
    """Read Lab 6 dimensions and bottom-row-first costs."""
    try:
        return Grid.from_costmap(costmap)
    except (AttributeError, TypeError) as error:
        raise ValueError("Expected Lab 6 costmap metadata and data") from error


def require_cell(cell):
    """Check input coordinates before using cells as dictionary keys."""
    if (
        not isinstance(cell, tuple)
        or len(cell) != 2
        or any(type(value) is not int for value in cell)
    ):
        raise ValueError(f"Expected an integer (column, row) tuple: {cell!r}")


def manhattan(first: Cell, second: Cell) -> int:
    """Four-connected admissible step-count heuristic."""
    return abs(first[0] - second[0]) + abs(first[1] - second[1])


def chebyshev(first: Cell, second: Cell) -> int:
    """Eight-connected unit-step distance."""
    return max(abs(first[0] - second[0]), abs(first[1] - second[1]))
