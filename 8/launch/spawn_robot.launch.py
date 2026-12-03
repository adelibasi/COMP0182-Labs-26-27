"""Spawn one named TurtleBot in a running Gazebo arena."""

import math
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from runpy import run_path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def spawn_robot(context):
    name = LaunchConfiguration("robot_name").perform(context)
    pose = [float(LaunchConfiguration(key).perform(context)) for key in ("x", "y", "yaw")]
    if not all(math.isfinite(value) for value in pose):
        raise ValueError("Give finite world coordinates for x, y and yaw")
    x, y, yaw = pose

    scripts = Path(__file__).resolve().parents[1] / "scripts"
    prepare_robot = run_path(str(scripts / "sim_assets.py"))["prepare_robot"]
    burger = Path(get_package_share_directory("turtlebot3_gazebo"))
    model_xml = ET.parse(burger / "models/turtlebot3_burger/model.sdf")
    # Give the IMU its link name so prepare_robot prefixes it like the LiDAR frame.
    imu = model_xml.find(".//plugin[@filename='libgazebo_ros_imu_sensor.so']")
    if imu is not None and imu.find("frame_name") is None:
        ET.SubElement(imu, "frame_name").text = "imu_link"
    sdf, urdf = prepare_robot(
        ET.tostring(model_xml.getroot(), encoding="unicode"),
        (burger / "urdf/turtlebot3_burger.urdf").read_text(),
        name,
        camera_enabled=LaunchConfiguration("camera").perform(context) == "true",
    )
    models = tempfile.TemporaryDirectory(prefix=f"{name}_")
    model = Path(models.name) / "model.sdf"
    model.write_text(sdf, encoding="utf-8")

    def spawn_finished(event, context):
        if not context.is_shutdown and event.returncode:
            raise RuntimeError(f"Gazebo could not spawn {name}")

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: models.cleanup())),
        Node(
            package="gazebo_ros",
            executable="spawn_entity.py",
            arguments=[
                "-entity", name, "-robot_namespace", name, "-file", str(model),
                "-x", str(x), "-y", str(y), "-z", "0.01", "-Y", str(yaw),
                "-timeout", "180",
            ],
            output="screen",
            on_exit=spawn_finished,
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace=name,
            parameters=[{
                "use_sim_time": True,
                "frame_prefix": f"{name}/",
                "robot_description": ParameterValue(urdf, value_type=str),
            }],
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_name", description="Robot namespace, e.g. tb_ada"),
        DeclareLaunchArgument("x", description="World x in metres"),
        DeclareLaunchArgument("y", description="World y in metres"),
        DeclareLaunchArgument("yaw", description="World heading in radians"),
        DeclareLaunchArgument("camera", default_value="false", choices=["true", "false"]),
        OpaqueFunction(function=spawn_robot),
    ])
