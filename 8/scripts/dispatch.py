"""Run the supplied two-robot demonstrations with Nav2 FollowPath."""

import argparse
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as NavPath
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sim_configuration import SERVERS
from sim_inputs import NAMES
from sim_routes import dense_path, reference_paths, waiting_phases
from tf2_ros import Buffer, TransformException, TransformListener


class Demonstration(Node):
    """Use FollowPath actions and observe map TF and live odometry."""

    def __init__(self, demo):
        super().__init__(
            "lab8_task1_demo",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.paths, self.radius = reference_paths(demo)
        self.phases = waiting_phases(self.paths) if demo == "waiting" else [self.paths]
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.path_clients = {
            key: ActionClient(self, FollowPath, f"/{name}/follow_path")
            for key, name in NAMES.items()
        }
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_publishers = {
            key: self.create_publisher(NavPath, f"/{name}/task1_path", qos)
            for key, name in NAMES.items()
        }
        self.odometry = {}
        self.subscriptions_odom = [
            self.create_subscription(
                Odometry,
                f"/{name}/odom",
                self.odom_callback(key),
                qos_profile_sensor_data,
            )
            for key, name in NAMES.items()
        ]
        self.handles = []
        self.pending = []
        self.last_motion_check = 0.0

    def odom_callback(self, key):
        def receive(message):
            name = NAMES[key]
            if (
                message.header.frame_id != f"{name}/odom"
                or message.child_frame_id != f"{name}/base_footprint"
            ):
                return
            velocity = message.twist.twist.linear
            speed = math.hypot(velocity.x, velocity.y)
            if not math.isfinite(speed):
                return
            self.odometry[key] = (
                time.monotonic(),
                speed,
                Time.from_msg(message.header.stamp).nanoseconds,
            )

        return receive

    def positions(self):
        now = self.get_clock().now().nanoseconds
        if now <= 0:
            return None
        positions = {}
        for key, name in NAMES.items():
            try:
                tf = self.buffer.lookup_transform(
                    "map", f"{name}/base_footprint", Time()
                )
            except TransformException:
                return None
            stamp = tf.header.stamp.sec * 10**9 + tf.header.stamp.nanosec
            if abs(now - stamp) > 2 * 10**9:
                return None
            point = tf.transform.translation
            if not all(math.isfinite(value) for value in (point.x, point.y)):
                return None
            positions[key] = (point.x, point.y)
        return positions

    def fresh_odometry(self):
        wall = time.monotonic()
        now = self.get_clock().now().nanoseconds
        return all(
            key in self.odometry
            and wall - self.odometry[key][0] <= 2
            and self.odometry[key][2] > 0
            and abs(now - self.odometry[key][2]) <= 2 * 10**9
            for key in NAMES
        )

    def collect_goals(self):
        """Keep each accepted handle even if its partner has not replied."""
        for future in self.pending[:]:
            if future.done():
                self.pending.remove(future)
                if future.exception() is None and future.result().accepted:
                    self.handles.append(future.result())

    def wait(self, ready, timeout, label, monitor=False, sim_time=False):
        def now():
            if sim_time:
                return self.get_clock().now().nanoseconds / 1e9
            return time.monotonic()

        deadline = now() + timeout
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            self.collect_goals()
            if monitor:
                self.check_motion()
            if ready():
                return
            if now() >= deadline:
                raise RuntimeError(f"Timed out: {label}")
        raise RuntimeError(f"Interrupted: {label}")

    def preflight(self):
        """Require active localisation, controller and safety nodes."""
        nodes = ["/map_server"]
        for name in NAMES.values():
            nodes.extend(f"/{name}/{server}" for server in ("amcl", *SERVERS))
        clients = [
            self.create_client(GetState, f"{node}/get_state") for node in nodes
        ]
        self.wait(
            lambda: all(c.service_is_ready() for c in clients),
            90,
            "lifecycle services",
        )
        deadline = time.monotonic() + 120
        while True:
            requests = [c.call_async(GetState.Request()) for c in clients]
            self.wait(
                lambda requests=requests: all(f.done() for f in requests),
                5,
                "lifecycle state responses",
            )
            inactive = [
                node
                for node, future in zip(nodes, requests, strict=True)
                if future.result().current_state.label != "active"
            ]
            if not inactive:
                break
            if time.monotonic() >= deadline:
                raise RuntimeError(f"Inactive lifecycle nodes: {inactive}")
            time.sleep(0.5)
        self.wait(
            lambda: (
                all(c.server_is_ready() for c in self.path_clients.values())
                and self.positions() is not None
                and self.fresh_odometry()
            ),
            30,
            "two FollowPath actions, map transforms and odometry",
        )
        self.check_endpoints("start", 0.20)
        self.get_logger().info("PASS: both SIM navigation stacks ready")

    def check_endpoints(self, kind, tolerance):
        actual = self.positions()
        if actual is None:
            raise RuntimeError("No fresh map transforms")
        for key, path in self.paths.items():
            point = path[0] if kind == "start" else path[-1]
            if math.dist(actual[key], point) > tolerance:
                raise RuntimeError(f"{key} not at {kind}; restart make sim")

    def path(self, points):
        world = dense_path(points)
        path = NavPath()
        path.header.frame_id = "map"
        path.header.stamp = self.get_clock().now().to_msg()
        for index, point in enumerate(world):
            if index + 1 < len(world):
                a, b = point, world[index + 1]
            else:
                a, b = world[index - 1], point
            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = point
            pose.pose.orientation.z = math.sin(yaw / 2)
            pose.pose.orientation.w = math.cos(yaw / 2)
            path.poses.append(pose)
        return path

    def phase(self, paths):
        requests = []
        for key, points in paths.items():
            goal = FollowPath.Goal()
            goal.path = self.path(points)
            goal.controller_id = "FollowPath"
            goal.goal_checker_id = "goal_checker"
            future = self.path_clients[key].send_goal_async(goal)
            self.pending.append(future)
            requests.append((key, future))
        self.wait(
            lambda: not self.pending,
            15,
            "FollowPath acceptance",
            monitor=True,
        )
        results = []
        for key, future in requests:
            handle = future.result()
            if handle.accepted:
                results.append((key, handle.get_result_async()))
        if len(results) != len(requests):
            raise RuntimeError("A FollowPath goal was rejected")

        def complete():
            for key, future in results:
                if (
                    future.done()
                    and future.result().status != GoalStatus.STATUS_SUCCEEDED
                ):
                    raise RuntimeError(f"{key}: FollowPath failed")
            return all(f.done() for _, f in results)

        self.wait(
            complete, 180, "FollowPath completion", monitor=True, sim_time=True
        )
        self.handles.clear()

    def check_motion(self):
        wall = time.monotonic()
        if wall - self.last_motion_check < 0.1:
            return
        self.last_motion_check = wall
        positions = self.positions()
        if positions is None or not self.fresh_odometry():
            raise RuntimeError("Lost fresh map TF or odometry; cancelling")
        separation = math.dist(positions["A"], positions["B"])
        if separation < 2 * self.radius:
            raise RuntimeError("Estimated footprint clearance breached")

    def run(self):
        self.preflight()
        for key, points in self.paths.items():
            self.path_publishers[key].publish(self.path(points))
        for index, paths in enumerate(self.phases, 1):
            if "B" not in paths:
                self.wait(
                    lambda: (
                        self.fresh_odometry() and self.odometry["B"][1] <= 0.01
                    ),
                    10,
                    "B stationary in holding cell",
                )
            self.get_logger().info(f"Phase {index}: {', '.join(paths)}")
            self.phase(paths)
        self.check_endpoints("goal", 0.15)
        self.get_logger().info("PASS: both FollowPath goals reached")

    def cancel_goals(self):
        cancellations = []
        deadline = time.monotonic() + 5
        while rclpy.ok() and time.monotonic() < deadline:
            self.collect_goals()
            cancellations.extend(h.cancel_goal_async() for h in self.handles)
            self.handles.clear()
            if not self.pending and all(f.done() for f in cancellations):
                break
            rclpy.spin_once(self, timeout_sec=0.1)
        confirmed = {
            CancelGoal.Response.ERROR_NONE,
            CancelGoal.Response.ERROR_GOAL_TERMINATED,
        }
        if (
            self.pending
            or self.handles
            or any(
                not future.done()
                or future.exception() is not None
                or future.result().return_code not in confirmed
                for future in cancellations
            )
        ):
            self.get_logger().error(
                "Goal cancellation unconfirmed; stop the make nav session"
            )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--demo", choices=["concurrent", "waiting"], required=True
    )
    args = parser.parse_args()
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Demonstration(args.demo)
    try:
        node.run()
    except (RuntimeError, KeyboardInterrupt) as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.cancel_goals()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
