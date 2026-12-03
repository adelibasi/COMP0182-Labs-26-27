"""Read, validate and write logical paths for the offline planner."""

import json
import math
from itertools import combinations
from pathlib import Path

import yaml

from exercises.supplied.paths import footprints_overlap, minimum_distance, position_at, validate_path


def footprint_radius():
    """Radius in metres of the circle enclosing the configured robot footprint."""
    tuning_file = Path(__file__).resolve().parents[1] / "config/nav_tuning.yaml"
    tuning = yaml.safe_load(tuning_file.read_text())
    return math.sqrt(2) * (tuning["body_radius_m"] + tuning["body_clearance_m"])


def validate_clearance(paths, step_m, radius):
    """Check simultaneous motion in grid units, including parked robots."""
    if not all(math.isfinite(v) and v > 0 for v in (step_m, radius)):
        raise ValueError("Cell size and footprint radius must be finite and positive")
    for step in range(max(map(len, paths.values()))):
        previous = max(0, step - 1)
        moves = [
            (name, position_at(path, previous), position_at(path, step))
            for name, path in paths.items()
        ]
        for (left, a0, a), (right, b0, b) in combinations(moves, 2):
            if a == b:
                raise ValueError(
                    f"Vertex collision at step {step}: {left} and {right} at {a}"
                )
            distance = minimum_distance(a0, a, b0, b) * step_m
            if footprints_overlap(distance, 2 * radius):
                if a0 == b and b0 == a:
                    reason = "Edge swap"
                elif distance == 0:
                    reason = "Crossing"
                else:
                    reason = "Insufficient footprint clearance"
                raise ValueError(
                    f"{reason} at steps {previous}–{step}: {left} {a0}->{a}, "
                    f"{right} {b0}->{b}. Separation {distance:.3f} m, "
                    f"required {2 * radius:.3f} m"
                )


def validate_schedule(scenario, paths, *, independent=False):
    """Check spatial routes, or allow waits and check for timed collisions."""
    if not isinstance(paths, dict) or set(paths) != set(scenario.robots):
        raise ValueError("Schedule must contain exactly the scenario agents")
    for name, robot in scenario.robots.items():
        try:
            validate_path(
                scenario.grid, robot.start, robot.goal, paths[name],
                allow_wait=not independent,
            )
        except ValueError as error:
            raise ValueError(f"{name}: {error}") from error
    if independent:
        return

    validate_clearance(paths, scenario.grid.resolution, footprint_radius())


def write_schedule(filename, scenario, paths, *, independent=False):
    """Save the validated agent-to-cells mapping in logical step order."""
    validate_schedule(scenario, paths, independent=independent)
    destination = Path(filename)
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(
        json.dumps(paths, indent=2) + "\n", encoding="utf-8"
    )


def read_schedule(filename, scenario, *, independent=False):
    """Read ordered cells and validate them against the selected endpoints."""
    paths = json.loads(Path(filename).read_text(encoding="utf-8"))
    if not isinstance(paths, dict):
        raise ValueError("Expected an object keyed by robot name")
    for name, cells in paths.items():
        if not isinstance(cells, list) or any(
            not isinstance(cell, list) for cell in cells
        ):
            raise ValueError(f"{name}: expected a list of coordinate pairs")
        paths[name] = [tuple(cell) for cell in cells]
    validate_schedule(scenario, paths, independent=independent)
    return paths
