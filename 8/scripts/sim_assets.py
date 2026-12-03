"""Prepare the namespaced TurtleBot3 Burger model and optional encoded camera."""

import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path


CAMERA_XYZ = (0.075, 0.0, 0.15)
OPTICAL_RPY = (-math.pi / 2, 0.0, -math.pi / 2)
CAMERA_HFOV = math.pi / 3


def numbers(values):
    return " ".join(format(value, ".15g") for value in values)


def child(parent, tag, value=None, **attributes):
    item = ET.SubElement(parent, tag, attributes)
    if value is not None:
        item.text = str(value)

    return item


def _tiny_inertia(link, mass):
    inertial = child(link, "inertial")
    child(inertial, "mass", mass)
    inertia = child(inertial, "inertia")
    for name in ("ixx", "iyy", "izz"):
        child(inertia, name, mass * 0.001)

    for name in ("ixy", "ixz", "iyz"):
        child(inertia, name, 0)


def prepare_robot(sdf_xml, urdf_xml, robot_name, *, camera_enabled=False):
    """Return an augmented SDF and URDF; existing robot collision shapes stay intact."""
    if not re.fullmatch(r"tb_[A-Za-z0-9_]+", robot_name):
        raise ValueError("robot_name must be the full tb_<NAME> namespace")

    sdf, urdf = ET.fromstring(sdf_xml), ET.fromstring(urdf_xml)
    model = sdf.find("model")
    if model is None or model.find("link[@name='base_link']") is None or urdf.find("link[@name='base_link']") is None:
        raise ValueError("Expected a stock Burger model with base_link")

    if model.find("link[@name='camera_link']") is not None or urdf.find("link[@name='camera_link']") is not None:
        raise ValueError("The supplied model already has camera_link")

    drive = model.find("plugin[@filename='libgazebo_ros_diff_drive.so']")
    if drive is None:
        raise ValueError("Expected the Gazebo Classic TurtleBot3 drive plugin")

    for tag in ("odometry_frame", "robot_base_frame", "frame_name"):
        for element in model.iter(tag):
            frame = (element.text or "").strip().lstrip("/")
            if frame and frame != "world" and not frame.startswith(robot_name + "/"):
                element.text = f"{robot_name}/{frame}"

    for plugin in model.iter("plugin"):
        ros = plugin.find("ros")
        if ros is None:
            ros = child(plugin, "ros")

        namespace = ros.find("namespace")
        if namespace is None:
            namespace = child(ros, "namespace")

        namespace.text = f"/{robot_name}"
    odometry = drive.find("odometry_source")
    if odometry is None:
        odometry = child(drive, "odometry_source")

    odometry.text = "0"
    for sensor in model.iter("sensor"):
        if sensor.get("type") in ("ray", "gpu_ray"):
            visible = sensor.find("visualize")
            if visible is None:
                visible = child(sensor, "visualize")

            visible.text = "false"

    # in Gazebo 11, SDF 1.7 supports explicit pose reference frames
    sdf.set("version", "1.7")
    camera_link = child(model, "link", name="camera_link")
    child(camera_link, "pose", numbers([*CAMERA_XYZ, 0, 0, 0]), relative_to="base_link")
    _tiny_inertia(camera_link, 0.001)
    if camera_enabled:
        sensor = child(camera_link, "sensor", name="lab7_rgb", type="camera")
        child(sensor, "always_on", "true")
        child(sensor, "update_rate", 24)
        child(sensor, "visualize", "false")
        camera = child(sensor, "camera")
        child(camera, "horizontal_fov", numbers([CAMERA_HFOV]))
        image = child(camera, "image")
        for key, value in (("width", 640), ("height", 480), ("format", "R8G8B8")):
            child(image, key, value)

        clip = child(camera, "clip")
        child(clip, "near", 0.03)
        child(clip, "far", 10)
        plugin = child(sensor, "plugin", name="lab7_camera", filename="libgazebo_ros_camera.so")
        ros = child(plugin, "ros")
        child(ros, "namespace", f"/{robot_name}")
        child(ros, "remapping", "camera/image_raw/ffmpeg:=camera/video_encoded")

        child(ros, "parameters", Path(__file__).resolve().parents[1] / "config/static/sim_camera.yaml")
        child(plugin, "camera_name", "camera")
        child(plugin, "frame_name", f"{robot_name}/camera_optical_frame")

    # an optical frame is a coordinate convention, not another physical body
    optical = child(model, "frame", name="camera_optical_frame", attached_to="camera_link")
    child(optical, "pose", numbers([0, 0, 0, *OPTICAL_RPY]), relative_to="camera_link")
    for name, parent, link, xyz, rpy in (
        ("camera_joint", "base_link", "camera_link", CAMERA_XYZ, (0, 0, 0)),
        ("camera_optical_joint", "camera_link", "camera_optical_frame", (0, 0, 0), OPTICAL_RPY),
    ):
        if link == "camera_link":
            joint = child(model, "joint", name=name, type="fixed")
            child(joint, "parent", parent)
            child(joint, "child", link)

        child(urdf, "link", name=link)
        joint = child(urdf, "joint", name=name, type="fixed")
        child(joint, "parent", link=parent)
        child(joint, "child", link=link)
        child(joint, "origin", xyz=numbers(xyz), rpy=numbers(rpy))
    # in Humble, spawn_entity.py parses file text as a Unicode XML string
    # a Unicode string containing an XML encoding declaration is rejected

    ET.indent(sdf, space="  ")
    ET.indent(urdf, space="  ")

    return ET.tostring(sdf, encoding="unicode"), ET.tostring(urdf, encoding="unicode")
