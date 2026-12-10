"""Start namespaced navigation for one SIM or REAL robot."""

from pathlib import Path
from runpy import run_path
from tempfile import TemporaryDirectory

import yaml
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnShutdown
from launch.frontend.parse_substitution import parse_substitution
from launch.substitutions import LaunchConfiguration
from launch.utilities import perform_substitutions
from launch_ros.actions import (
    Node,
    PushRosNamespace,
    SetParameter,
    SetParametersFromFile,
    SetRemap,
)


def scope_parameters(context, name):
    """Put the Nav2 parameters under the names of this robot's nodes."""
    template = (Path(__file__).resolve().parents[1] / "config/static/nav2.yaml").read_text(encoding="utf-8")
    parameters = yaml.safe_load(perform_substitutions(context, parse_substitution(template)))
    directory = TemporaryDirectory(prefix=f"{name}_nav_")
    path = Path(directory.name) / "nav2.yaml"
    path.write_text(yaml.safe_dump({name: parameters}), encoding="utf-8")
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: directory.cleanup())),
        SetParametersFromFile(str(path)),
    ]


def navigate_robot(context):
    name = LaunchConfiguration("robot_name").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context) == "true"
    actions = run_path(str(Path(__file__).with_name("nav.launch.py")))["_nodes"](context)
    # scope the tuning variables before starting the servers and costmaps
    first_node = next(i for i, action in enumerate(actions) if isinstance(action, Node))
    actions.insert(first_node, OpaqueFunction(function=scope_parameters, args=[name]))
    return [
        PushRosNamespace(name),
        SetParameter(name="use_sim_time", value=use_sim_time),
        # the planner and its client both use this absolute service name
        SetRemap(src="/student_plan", dst=f"/{name}/student_plan"),
        *actions,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_name", description="Robot namespace, e.g. tb_ada"),
        DeclareLaunchArgument("use_sim_time", default_value="true", choices=["true", "false"]),
        OpaqueFunction(function=navigate_robot),
    ])
