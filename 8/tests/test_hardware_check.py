"""Exercise the physical preflight with Humble messages and no ROS graph."""

import io
import unittest
from contextlib import redirect_stderr, redirect_stdout
from importlib.util import find_spec
from types import SimpleNamespace
from unittest.mock import Mock, patch


@unittest.skipUnless(find_spec("rclpy"), "requires Humble message libraries")
class HardwareCheckTests(unittest.TestCase):
    def setUp(self):
        from scripts import check_hardware

        self.check = check_hardware
        self.load_robot("tb_ada")
        self.elapsed = 0.0
        self.node = Mock()
        self.node.get_clock().now.side_effect = lambda: self.check.Time(
            seconds=100 + self.elapsed,
        )
        self.twist = SimpleNamespace(topic_type="geometry_msgs/msg/Twist")
        self.node.get_subscriptions_info_by_topic.return_value = [self.twist]
        clock = patch.object(
            self.check, "time", monotonic=lambda: self.elapsed,
        )
        clock.start()
        self.addCleanup(clock.stop)

    def load_robot(self, name):
        from geometry_msgs.msg import TransformStamped

        self.scan = self.check.LaserScan()
        self.scan.header.frame_id = f"{name}/base_scan"
        self.scan.header.stamp.sec = 100
        self.scan.ranges = [1.0, float("inf")]
        self.odom = self.check.Odometry()
        self.odom.header.frame_id = f"{name}/odom"
        self.odom.child_frame_id = f"{name}/base_footprint"
        self.odom.header.stamp.sec = 99
        self.seen = {"scan": (self.scan, 0.0), "odom": (self.odom, 0.0)}

        self.buffer = self.check.Buffer()
        tf = TransformStamped()
        tf.transform.rotation.w = 1.0
        tf.header = self.odom.header
        tf.child_frame_id = self.odom.child_frame_id
        self.buffer.set_transform(tf, "driver")
        mount = TransformStamped()
        mount.transform.rotation.w = 1.0
        mount.header.frame_id = self.odom.child_frame_id
        mount.child_frame_id = self.scan.header.frame_id
        self.buffer.set_transform_static(mount, "urdf")

    def problems(self):
        return self.check.hardware_problems(
            self.node, self.buffer, "tb_ada", self.seen,
        )

    def test_staff_frames_independent_stamps_and_static_mount(self):
        self.assertEqual(self.problems(), [])
        self.node.get_subscriptions_info_by_topic.assert_called_once_with(
            "/tb_ada/cmd_vel",
        )

    def test_foreign_unprefixed_and_incorrect_frames(self):
        for obj, field, wrong in (
            (self.scan.header, "frame_id", "tb_alan/base_scan"),
            (self.scan.header, "frame_id", "base_scan"),
            (self.odom.header, "frame_id", "tb_alan/odom"),
            (self.odom, "child_frame_id", "tb_ada/base_link"),
        ):
            with self.subTest(wrong=wrong):
                original = getattr(obj, field)
                setattr(obj, field, wrong)
                self.assertIn(wrong, " ".join(self.problems()))
                setattr(obj, field, original)

    def test_bad_header_stamps_on_either_stream(self):
        for topic, (message, _) in self.seen.items():
            original = message.header.stamp.sec
            for seconds in (0, -1, 97, 101):
                with self.subTest(topic=topic, seconds=seconds):
                    message.header.stamp.sec = seconds
                    self.assertIn(f"/tb_ada/{topic} timestamp",
                                  " ".join(self.problems()))
            message.header.stamp.sec = original

    def test_old_receipts_with_current_ros_stamps(self):
        for topic, (sample, received) in self.seen.items():
            with self.subTest(topic=topic):
                self.seen[topic] = (sample, received - 3)
                self.assertIn(f"no recent sample on /tb_ada/{topic}",
                              self.problems())
                self.seen[topic] = (sample, received)

    def test_stale_dynamic_tf_and_missing_mount(self):
        # Latest TF exists, but cannot transform this newer odometry sample.
        self.odom.header.stamp.sec = 100
        errors = self.problems()
        self.assertEqual(len(errors), 1)
        self.assertIn("tb_ada/odom -> tb_ada/base_footprint", errors[0])
        self.buffer = self.check.Buffer()
        self.assertIn("tb_ada/base_footprint -> tb_ada/base_scan",
                      " ".join(self.problems()))

    def test_empty_scan_and_nonfinite_odometry(self):
        self.scan.ranges = []
        self.odom.pose.pose.position.y = float("nan")
        errors = self.problems()
        self.assertIn("/tb_ada/scan has no ranges", errors)
        self.assertIn("/tb_ada/odom position is not finite", errors)

    def test_missing_samples(self):
        self.seen.clear()
        errors = self.problems()
        for topic in ("scan", "odom"):
            self.assertIn(f"no sample on /tb_ada/{topic}", errors)

    def probe(self, twist_after):
        callbacks = {}

        def subscribe(msg_type, topic, callback, qos):
            callbacks[topic] = callback

        def spin(node, timeout_sec):
            if self.elapsed == 0:
                callbacks["/tb_ada/scan"](self.scan)
                callbacks["/tb_ada/odom"](self.odom)
            self.elapsed = round(self.elapsed + timeout_sec, 6)
            self.assertLessEqual(self.elapsed, 12)

        def subscribers(topic):
            self.assertEqual(topic, "/tb_ada/cmd_vel")
            if self.elapsed >= twist_after:
                return [self.twist]
            stamped = "geometry_msgs/msg/TwistStamped"
            return [SimpleNamespace(topic_type=stamped)]

        self.node.create_subscription.side_effect = subscribe
        self.node.get_subscriptions_info_by_topic.side_effect = subscribers
        errors = io.StringIO()
        with (
            patch.object(self.check, "Node", return_value=self.node),
            patch.object(self.check, "Buffer", return_value=self.buffer),
            patch.object(self.check, "TransformListener"),
            patch.object(self.check, "rclpy", spin_once=spin),
            patch("sys.argv", ["check_hardware.py", "tb_ada"]),
            redirect_stderr(errors), redirect_stdout(io.StringIO()),
        ):
            result = self.check.main()
        return result, errors.getvalue()

    def test_waits_for_twist_discovery(self):
        result, errors = self.probe(twist_after=0.6)
        self.assertEqual(result, 0, errors)
        self.assertEqual(self.elapsed, 0.6)

    def test_foreign_robot_with_a_complete_tf_chain(self):
        self.load_robot("tb_alan")
        result, errors = self.probe(twist_after=0)
        self.assertEqual(result, 1)
        self.assertIn("tb_alan/base_scan", errors)
        self.assertIn("tb_alan/odom", errors)

    def test_replayed_samples_with_matching_tf(self):
        self.node.get_clock().now.side_effect = lambda: self.check.Time(
            seconds=115 + self.elapsed,
        )
        result, errors = self.probe(twist_after=0)
        self.assertEqual(result, 1)
        self.assertIn("/tb_ada/scan timestamp", errors)
        self.assertIn("/tb_ada/odom timestamp", errors)

    def test_waits_for_tf_after_discovery(self):
        can_transform = self.buffer.can_transform

        def delayed_tf(*args):
            return self.elapsed >= 0.6 and can_transform(*args)

        with patch.object(self.buffer, "can_transform", delayed_tf):
            result, errors = self.probe(twist_after=0)
        self.assertEqual(result, 0, errors)
        self.assertEqual(self.elapsed, 0.6)

    def test_cached_samples_expire_while_waiting(self):
        result, errors = self.probe(twist_after=5)
        self.assertEqual(result, 1)
        self.assertEqual(self.elapsed, 12)
        self.assertIn("no recent sample on /tb_ada/scan", errors)
        self.assertIn("no recent sample on /tb_ada/odom", errors)

    def test_wrong_subscriber_type_times_out(self):
        result, errors = self.probe(twist_after=float("inf"))
        self.assertEqual(result, 1)
        self.assertEqual(self.elapsed, 12)
        self.assertIn("/tb_ada/cmd_vel", errors)
