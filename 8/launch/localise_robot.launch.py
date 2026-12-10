"""Localise one TurtleBot on the shared map; seed poses only in SIM."""

import math
import re
from pathlib import Path
from runpy import run_path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def localise_robot(context):
    name = LaunchConfiguration("robot_name").perform(context)
    if not re.fullmatch(r"tb_[A-Za-z0-9_]+", name):
        raise ValueError("Use a robot name such as tb_ada")
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context) == "true"
    initial_pose = {"set_initial_pose": False}
    if use_sim_time:
        x, y, yaw = (float(LaunchConfiguration(key).perform(context)) for key in ("x", "y", "yaw"))
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            raise ValueError("Give finite map coordinates for x, y and yaw")
        initial_pose = {"set_initial_pose": True, "initial_pose.x": x,
                        "initial_pose.y": y, "initial_pose.yaw": yaw}

    config = Path(__file__).resolve().parents[1] / "config"
    helpers = run_path(str(Path(__file__).with_name("amcl.launch.py")))
    tuning = helpers["_tuning_parameters"](config / "amcl_tuning.yaml")
    return [
        Node(
            package="nav2_amcl",
            executable="amcl",
            name="amcl",
            namespace=name,
            parameters=[
                str(config / "static/amcl.yaml"),
                tuning,
                {
                    "use_sim_time": use_sim_time,
                    "base_frame_id": f"{name}/base_footprint",
                    "odom_frame_id": f"{name}/odom",
                    "scan_topic": "scan",
                    "map_topic": "/map",
                    **initial_pose,
                },
            ],
            output="screen",
            on_exit=helpers["_stop_session"],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_localisation",
            namespace=name,
            parameters=[{
                "use_sim_time": use_sim_time,
                "autostart": True,
                "node_names": ["amcl"],
                "bond_timeout": 0.0,
                "attempt_respawn_reconnection": False,
            }],
            output="screen",
            on_exit=helpers["_stop_session"],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_name", description="Robot namespace, e.g. tb_ada"),
        DeclareLaunchArgument("x", default_value="", description="Initial map x in metres (SIM only)"),
        DeclareLaunchArgument("y", default_value="", description="Initial map y in metres (SIM only)"),
        DeclareLaunchArgument("yaw", default_value="", description="Initial map heading in radians (SIM only)"),
        DeclareLaunchArgument("use_sim_time", default_value="true", choices=["true", "false"]),
        OpaqueFunction(function=localise_robot),
    ])
