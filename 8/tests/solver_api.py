"""Choose the student's exercises; staff may explicitly choose reference."""

import importlib
import os


def load(name, exercise):
    """Load a contract function without substituting a completed solution."""
    target = os.environ.get("TASK2_PLANNER", "exercises")
    module = f"exercises.{exercise}" if target == "exercises" else target
    return getattr(importlib.import_module(module), name)
