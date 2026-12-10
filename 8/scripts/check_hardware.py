"""Bounded, read-only check of a demonstrator-started Humble TurtleBot."""

import math
import re
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

# Both staff drivers stamp samples in REAL time. Allow the same two-second
# freshness window as Lab 8 dispatch, including time spent awaiting discovery.
MAX_SAMPLE_AGE = 2


def hardware_problems(node, buffer, name, seen):
    """Check the selected robot's samples, TF and command subscriber."""
    base_frame = f"{name}/base_footprint"
    scan_frame = f"{name}/base_scan"
    odom_frame = f"{name}/odom"
    now_ns = node.get_clock().now().nanoseconds
    now = time.monotonic()
    problems = []
    for topic, target, source in (
        ("scan", base_frame, scan_frame),
        ("odom", odom_frame, base_frame),
    ):
        path = f"/{name}/{topic}"
        if topic not in seen:
            problems.append(f"no sample on {path}")
            continue

        msg, received = seen[topic]
        frame = msg.header.frame_id
        if topic == "scan":
            if frame != scan_frame:
                problems.append(
                    f"{path} frame {frame!r}, expected {scan_frame}"
                )
            if not msg.ranges:
                problems.append(f"{path} has no ranges")
        else:
            if (frame, msg.child_frame_id) != (odom_frame, base_frame):
                problems.append(
                    f"{path} frames {frame!r} -> {msg.child_frame_id!r}, "
                    f"expected {odom_frame} -> {base_frame}"
                )
            position = msg.pose.pose.position
            if not all(math.isfinite(v) for v in (position.x, position.y)):
                problems.append(f"{path} position is not finite")

        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 10**9 + stamp.nanosec
        if now - received > MAX_SAMPLE_AGE:
            problems.append(f"no recent sample on {path}")
        if (
            not 0 <= stamp.nanosec < 10**9 or stamp_ns <= 0
            or not 0 <= now_ns - stamp_ns <= MAX_SAMPLE_AGE * 10**9
        ):
            problems.append(f"{path} timestamp is invalid, stale or future")
        elif not buffer.can_transform(target, source, Time.from_msg(stamp)):
            problems.append(f"missing TF {target} -> {source} at {path} stamp")

    cmd_vel = f"/{name}/cmd_vel"
    subscribers = node.get_subscriptions_info_by_topic(cmd_vel)
    twist = "geometry_msgs/msg/Twist"
    if not any(ep.topic_type == twist for ep in subscribers):
        problems.append(f"{cmd_vel} has no Humble {twist} subscriber")
    return problems


def main():
    if len(sys.argv) != 2 or not re.fullmatch(r"tb_[A-Za-z0-9_]+", sys.argv[1]):
        print("robot_name must be tb_<NAME> (e.g. tb_ada)", file=sys.stderr)

        return 2

    name = sys.argv[1]
    rclpy.init()
    node = Node("lab6_hardware_check")
    seen = {}

    def record(topic, message):
        seen[topic] = (message, time.monotonic())

    node.create_subscription(
        LaserScan,
        f"/{name}/scan",
        lambda msg: record("scan", msg),
        qos_profile_sensor_data,
    )
    node.create_subscription(
        Odometry,
        f"/{name}/odom",
        lambda msg: record("odom", msg),
        qos_profile_sensor_data,
    )
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    deadline = time.monotonic() + 12
    try:
        problems = hardware_problems(node, buffer, name, seen)
        while problems and (remaining := deadline - time.monotonic()) > 0:
            rclpy.spin_once(node, timeout_sec=min(0.1, remaining))
            problems = hardware_problems(node, buffer, name, seen)

        if problems:
            print("Hardware check failed: " + "; ".join(problems), file=sys.stderr)

            return 1

        print(f"Ready: /{name}/scan, /{name}/odom, TF and Twist.")

        return 0
    finally:
        del listener
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
