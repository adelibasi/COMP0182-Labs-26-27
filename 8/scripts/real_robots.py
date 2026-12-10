"""Select allocated physical robot names without simulation poses."""

import argparse
import re
from pathlib import Path

import yaml


def real_robot_names(robots_file="", robot_name=""):
    """Accept one namespace or a YAML list of unique namespaces."""
    if bool(robots_file) == bool(robot_name):
        raise ValueError("Set exactly one of ROBOTS or ROBOT_NAME for REAL")
    if robot_name:
        names = [robot_name]
    else:
        entries = yaml.safe_load(Path(robots_file).read_text(encoding="utf-8"))
        if not isinstance(entries, list) or not entries:
            raise ValueError("List at least one allocated physical robot")
        if any(not isinstance(entry, dict) or set(entry) != {"robot_name"}
               for entry in entries):
            raise ValueError("REAL entries need only robot_name, not simulation poses")
        names = [entry["robot_name"] for entry in entries]
    if any(not isinstance(name, str) or not re.fullmatch(r"tb_[A-Za-z0-9_]+", name)
           for name in names):
        raise ValueError("Use full allocated namespaces such as tb_ada")
    if len(set(names)) != len(names):
        raise ValueError("Physical robot names must be unique")
    return names


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robots-file", default="")
    parser.add_argument("--robot-name", default="")
    args = parser.parse_args()
    try:
        print(" ".join(real_robot_names(args.robots_file, args.robot_name)))
    except (OSError, ValueError, yaml.YAMLError) as error:
        parser.exit(2, f"{error}\n")


if __name__ == "__main__":
    main()
