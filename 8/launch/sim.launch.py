"""Start Gazebo with the local arena and the first robot."""

import os
import re
import sys
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_nodes(context):
    name = LaunchConfiguration("robot_name").perform(context)
    if not re.fullmatch(r"tb_[A-Za-z0-9_]+", name):
        raise ValueError("robot_name must be tb_<NAME> (e.g. tb_ada)")

    lab_dir = Path(__file__).resolve().parents[1]
    world_path = lab_dir / "worlds/arena.world"
    sys.path.insert(0, str(lab_dir / "scripts"))
    from sim_assets import prepare_robot

    gazebo_ros = Path(get_package_share_directory("gazebo_ros"))
    burger = Path(get_package_share_directory("turtlebot3_gazebo"))
    sdf, urdf = prepare_robot(
        (burger / "models/turtlebot3_burger/model.sdf").read_text(),
        (burger / "urdf/turtlebot3_burger.urdf").read_text(), name,
    )
    model_dir = tempfile.TemporaryDirectory(prefix=f"{name}_")
    model_path = Path(model_dir.name) / "model.sdf"
    model_path.write_text(sdf, encoding="utf-8")

    return [
        SetEnvironmentVariable(
            "GAZEBO_MODEL_PATH",
            ":".join(path for path in (str(burger / "models"),
                                      os.environ.get("GAZEBO_MODEL_PATH", "")) if path),
        ),
        RegisterEventHandler(
            OnShutdown(on_shutdown=lambda event, context: model_dir.cleanup())
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo_ros / "launch/gzserver.launch.py")),
            launch_arguments={"world": str(world_path)}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo_ros / "launch/gzclient.launch.py")),
            condition=IfCondition(LaunchConfiguration("gui")),
        ),
        Node(
            package="gazebo_ros",
            executable="spawn_entity.py",
            output="screen",
            arguments=[
                "-entity", name,
                "-file", str(model_path),
                "-robot_namespace", name,
                "-x", LaunchConfiguration("x"),
                "-y", LaunchConfiguration("y"),
                "-z", "0.01",
                "-Y", LaunchConfiguration("yaw"),
                "-timeout", "180",
            ],
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace=name,
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "robot_description": ParameterValue(urdf, value_type=str),
                "frame_prefix": f"{name}/",
            }],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "robot_name", description="Full namespace tb_<NAME> (e.g. tb_ada)"
        ),
        DeclareLaunchArgument(
            "gui", default_value="true", choices=["true", "false"],
            description="Show the Gazebo window",
        ),
        DeclareLaunchArgument("x", description="World x position in metres"),
        DeclareLaunchArgument("y", description="World y position in metres"),
        DeclareLaunchArgument("yaw", description="World heading in radians"),
        OpaqueFunction(function=_launch_nodes),
    ])
