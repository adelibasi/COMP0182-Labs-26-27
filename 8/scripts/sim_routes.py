"""Map-frame waypoints for the supplied Nav2 demonstrations."""

import math
from itertools import pairwise
from pathlib import Path

import yaml

from sim_inputs import read_arena


def reference_paths(demo):
    """Convert the configured cells and passing-lane offsets to world metres."""
    lab = Path(__file__).resolve().parents[1]
    config = yaml.safe_load((lab / "config/static/demonstrations.yaml").read_text())
    tuning = yaml.safe_load((lab / "config/nav_tuning.yaml").read_text())
    (tx, ty, yaw), _ = read_arena(lab / "worlds/arena.world")
    radius = math.sqrt(2) * (tuning["body_radius_m"] + tuning["body_clearance_m"])
    spacing = config["step_m"]
    if not all(math.isfinite(v) and v > 0 for v in (radius, spacing)):
        raise ValueError("Invalid waypoint spacing or footprint")
    ox, oy = config["cell_00_center_arena_m"]
    offsets = {(x, y): dy for x, y, dy in config[demo]["waypoint_y_offsets_m"]}
    c, s = math.cos(yaw), math.sin(yaw)
    paths = {}
    for name, cells in config[demo]["paths"].items():
        points = []
        for col, row in cells:
            x = ox + spacing * col
            y = oy + spacing * row + offsets.get((col, row), 0)
            points.append((tx + c * x - s * y, ty + s * x + c * y))
        paths[name] = points
    return paths, radius


def initial_poses():
    """Both demos start along the same approach to the crossing."""
    poses = {}
    paths, _ = reference_paths("concurrent")
    for name, path in paths.items():
        x, y = path[0]
        target = next((point for point in path if point != (x, y)), None)
        if target is None:
            raise ValueError(f"{name}: the route has no initial direction")
        poses[name] = (x, y, math.atan2(target[1] - y, target[0] - x))
    return poses


def waiting_phases(paths):
    """B holds until A has passed the entrance to the holding cell."""
    a, b = paths["A"], paths["B"]
    hold = next((i for i, (p, q) in enumerate(pairwise(b)) if p == q), None)
    if hold is None or hold < 2 or hold >= len(a):
        raise ValueError("B needs a holding waypoint after the shared approach")
    approach = hold - 1
    entrance = b[approach]
    leave = next((i for i in range(hold + 1, len(b)) if b[i] != b[hold]), None)
    if leave is None or b[leave] != entrance or entrance not in a[hold:-1]:
        raise ValueError("B must return through an entrance that A passes")
    clear = a.index(entrance, hold) + 1
    return [
        {"A": a[: approach + 1], "B": b[: hold + 1]},
        {"A": a[approach : clear + 1]},
        {"A": a[clear:], "B": b[leave - 1:]},
    ]


def dense_path(points, resolution=0.05):
    """Sample each line segment at the existing map resolution."""
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError("Path resolution must be finite and positive")
    if len(points) < 2:
        raise ValueError("A navigation path needs at least two points")
    if any(not math.isfinite(value) for point in points for value in point):
        raise ValueError("Navigation points must be finite")
    result = [points[0]]
    for start, end in pairwise(points):
        count = math.ceil(math.dist(start, end) / resolution)
        for index in range(1, count + 1):
            fraction = index / count
            result.append(
                tuple(
                    a + (b - a) * fraction
                    for a, b in zip(start, end, strict=True)
                )
            )
    if len(result) < 2:
        raise ValueError("A navigation path must include movement")
    return result
