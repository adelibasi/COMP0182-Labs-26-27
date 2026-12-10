"""Exercise launch arguments and Make guards without starting ROS processes."""

import logging
import os
import subprocess
import tempfile
import unittest
from importlib.util import find_spec
from pathlib import Path
from runpy import run_path
from unittest.mock import patch

LAB = Path(__file__).resolve().parents[1]


class MakeGuardTests(unittest.TestCase):
    def make(self, *args):
        return subprocess.run(
            ["make", "-s", "--no-print-directory", "ENV_FILE=/dev/null",
             *args],
            cwd=LAB, env={"PATH": os.defpath}, check=False,
            text=True, capture_output=True,
        )

    def test_domain(self):
        for value in ("0", "1", "99", "100", "231", "232"):
            with self.subTest(value=value):
                result = self.make("require-domain", f"ROS_DOMAIN_ID={value}")
                self.assertEqual(result.returncode, 0, result.stderr)
        for value in ("", "00", "01", "0232", "-1", "+1", "233", "1.0",
                      "18446744073709551616", "REPLACE_WITH_ASSIGNED_DOMAIN"):
            with self.subTest(value=value):
                result = self.make("require-domain", f"ROS_DOMAIN_ID={value}")
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("ROS_DOMAIN_ID", result.stderr)

    def test_rviz_guard_for_each_clock_mode(self):
        for clock, guard in (("true", "SIM"), ("false", "REAL")):
            with self.subTest(clock=clock):
                result = self.make("-n", "rviz", f"USE_SIM_TIME={clock}")
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn(f"{guard} requires USE_SIM_TIME=", result.stdout)
                if clock == "false":
                    self.assertIn("scripts/real_robots.py", result.stdout)

        # Exercise the guard with a shell no-op in place of the launch.
        result = self.make(
            "-o", "require-overlay", "rviz", "ROS_OVERLAY=:",
            "ROS_DOMAIN_ID=0", "USE_SIM_TIME=true", "ROS_LOCALHOST_ONLY=0",
        )
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("SIM requires", result.stderr)

    def test_teleop_passes_burger_to_namespaced_command(self):
        # Stand in for ros2 so we observe the actual environment and arguments.
        with tempfile.TemporaryDirectory() as temp:
            spy = Path(temp) / "ros2"
            spy.write_text('#!/bin/sh\necho "$TURTLEBOT3_MODEL $*"\n')
            spy.chmod(0o755)
            result = self.make(
                "-o", "require-real-single", "-o", "check-hardware", "teleop",
                f"ROS_BASE=export PATH={temp} &&", "ROBOT_NAME=tb_ada",
                "TURTLEBOT3_MODEL=waffle",
            )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout.splitlines()[-1], (
            "burger run turtlebot3_teleop teleop_keyboard --ros-args "
            "-r cmd_vel:=/tb_ada/cmd_vel"
        ))
        guards = self.make("-n", "teleop", "ROBOT_NAME=tb_ada")
        self.assertIn("scripts/check_hardware.py", guards.stdout)
        self.assertIn("Select one allocated robot", guards.stdout)


class NavigationLaunchTests(unittest.TestCase):
    @unittest.skipUnless(find_spec("launch_ros"), "requires Humble launch")
    @patch("launch.logging.get_logger", logging.getLogger)
    def test_planner_process_remaps(self):
        from launch import LaunchContext
        from launch.actions import ExecuteProcess, SetLaunchConfiguration
        from launch.utilities import perform_substitutions
        from launch_ros.actions import Node, PushRosNamespace, SetRemap

        context = LaunchContext()
        context.launch_configurations.update(
            robot_name="tb_alan", use_sim_time="false",
        )
        launch = run_path(str(LAB / "launch/navigate_robot.launch.py"))
        commands = {}
        planners = {"planner_server", "planner_service.py"}
        with (
            tempfile.TemporaryDirectory() as temp,
            patch("tempfile.tempdir", temp),
            patch.object(ExecuteProcess, "execute", return_value=None),
        ):
            for action in launch["navigate_robot"](context):
                if isinstance(action, (PushRosNamespace, SetRemap,
                                       SetLaunchConfiguration)):
                    action.execute(context)
                elif isinstance(action, Node) and (
                    action.node_executable in planners
                ):
                    action.execute(context)
                    commands[action.node_executable] = [
                        perform_substitutions(context, arg)
                        for arg in action.cmd[1:]
                    ]
        self.assertEqual(set(commands), planners)
        for args in commands.values():
            self.assertIn("__ns:=/tb_alan", args)
            self.assertIn("/student_plan:=/tb_alan/student_plan", args)
        self.assertFalse(any(arg.startswith("__node:=")
                             for arg in commands["planner_server"]))
