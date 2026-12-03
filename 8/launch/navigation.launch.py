"""Start a simulation, localisation, navigation or RViz session for Lab 8."""

import math
import os
import re
import sys
import tempfile
from pathlib import Path
from runpy import run_path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def robot_poses(filename):
    """Read robot namespaces and world poses from a YAML list."""
    entries = yaml.safe_load(Path(filename).read_text(encoding="utf-8"))
    if not isinstance(entries, list) or not entries:
        raise ValueError("List at least one robot in the robots file")

    robots = {}
    for entry in entries:
        if not isinstance(entry, dict) or set(entry) != {"robot_name", "x", "y", "yaw"}:
            raise ValueError("Each robot needs robot_name, x, y and yaw")
        name = entry["robot_name"]
        if not isinstance(name, str) or not re.fullmatch(r"tb_[A-Za-z0-9_]+", name):
            raise ValueError("Use a robot name such as tb_ada")
        if name in robots:
            raise ValueError(f"Robot names must be unique: {name}")
        pose = [entry["x"], entry["y"], entry["yaw"]]
        if any(type(v) not in (int, float) or not math.isfinite(v) for v in pose):
            raise ValueError(f"{name} must have finite coordinates")
        robots[name] = pose
    return robots


def include(path, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items()
    )


def robot_launches(filename, robots, *, with_pose=True, **arguments):
    """Launch one instance per namespace. Spawning and AMCL also need the pose."""
    launch_file = Path(__file__).with_name(filename)
    actions = []
    for name, (x, y, yaw) in robots.items():
        pose = {"x": str(x), "y": str(y), "yaw": str(yaw)} if with_pose else {}
        robot = include(launch_file, robot_name=name, **pose, **arguments)
        actions.append(GroupAction(actions=[robot]))
    return actions


def simulation(lab_dir, robots):
    """Start the shared arena, then spawn each robot at its own pose."""
    world = lab_dir / "worlds/arena.world"
    burger_models = Path(get_package_share_directory("turtlebot3_gazebo")) / "models"
    gazebo = Path(get_package_share_directory("gazebo_ros")) / "launch/gazebo.launch.py"
    model_paths = [str(burger_models), os.environ.get("GAZEBO_MODEL_PATH", "")]
    return [
        SetEnvironmentVariable("GAZEBO_MODEL_PATH", os.pathsep.join(filter(None, model_paths))),
        include(gazebo, world=str(world), gui=LaunchConfiguration("gui")),
        *robot_launches("spawn_robot.launch.py", robots, camera=LaunchConfiguration("camera")),
    ]


def localisation(robots, map_file):
    """Publish the arena map once and localise each robot against it."""
    stop_session = run_path(str(Path(__file__).with_name("amcl.launch.py")))["_stop_session"]
    return [
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            parameters=[{
                "use_sim_time": True,
                "yaml_filename": map_file,
                "frame_id": "map",
            }],
            output="screen",
            on_exit=stop_session,
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_map",
            parameters=[{
                "use_sim_time": True,
                "autostart": True,
                "node_names": ["map_server"],
                "bond_timeout": 0.0,
                "attempt_respawn_reconnection": False,
            }],
            output="screen",
            on_exit=stop_session,
        ),
        *robot_launches("localise_robot.launch.py", robots),
    ]


def visualisation(lab_dir, names, directory, camera, use_sim_time):
    from sim_configuration import rviz_configuration

    rviz = directory / "lab8.rviz"
    rviz.write_text(
        yaml.safe_dump(rviz_configuration(lab_dir, names, camera)),
        encoding="utf-8",
    )
    return [
        Node(
            package="rviz2",
            executable="rviz2",
            output="screen",
            arguments=["-d", str(rviz)],
            parameters=[{"use_sim_time": use_sim_time}],
        )
    ]


def launch_component(context):
    lab_dir = Path(__file__).resolve().parents[1]
    sys.path.insert(0, str(lab_dir / "scripts"))
    from sim_inputs import NAMES, check_master_available
    from sim_routes import initial_poses

    component = LaunchConfiguration("component").perform(context)
    robots_file = LaunchConfiguration("robots_file").perform(context)
    if robots_file:
        robots = robot_poses(robots_file)
        labels = {name: name for name in robots}
    else:
        starts = initial_poses()
        robots = {name: starts[key] for key, name in NAMES.items()}
        labels = NAMES

    runtime = tempfile.TemporaryDirectory(prefix=f"lab8_{component}_")
    directory = Path(runtime.name)
    if component == "sim":
        check_master_available()
        actions = simulation(lab_dir, robots)
    elif component == "localise":
        actions = localisation(robots, LaunchConfiguration("map_file").perform(context))
    elif component == "nav":
        actions = robot_launches("navigate_robot.launch.py", robots, with_pose=False)
    elif component == "rviz":
        camera = LaunchConfiguration("camera").perform(context) == "true"
        use_sim_time = LaunchConfiguration("use_sim_time").perform(context) == "true"
        actions = visualisation(lab_dir, labels, directory, camera, use_sim_time)
    else:
        raise ValueError(f"Unknown launch component: {component}")
    return [
        RegisterEventHandler(
            OnShutdown(on_shutdown=lambda *_: runtime.cleanup())
        ),
        *actions,
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "map_file", default_value=str(Path(__file__).resolve().parents[1] / "maps/arena.yaml")
            ),
            DeclareLaunchArgument(
                "robots_file", default_value="", description="Simulation robot poses in YAML"
            ),
            DeclareLaunchArgument(
                "component", choices=["sim", "localise", "nav", "rviz"]
            ),
            DeclareLaunchArgument(
                "gui", default_value="false", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "camera", default_value="false", choices=["true", "false"]
            ),
            DeclareLaunchArgument("use_sim_time", default_value="true", choices=["true", "false"]),
            OpaqueFunction(function=launch_component),
        ]
    )
