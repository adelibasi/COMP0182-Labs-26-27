"""Offline checks for physical robot selection and RViz configuration."""

import tempfile
import unittest
from pathlib import Path

from scripts.real_robots import real_robot_names
from scripts.sim_configuration import rviz_configuration

LAB = Path(__file__).resolve().parents[1]


class RealConfigurationTests(unittest.TestCase):
    def test_single_robot(self):
        self.assertEqual(real_robot_names(robot_name="tb_ada"), ["tb_ada"])

    def test_pair(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "robots.yaml"
            path.write_text("- robot_name: tb_ada\n- robot_name: tb_alan\n")
            self.assertEqual(real_robot_names(str(path)), ["tb_ada", "tb_alan"])

    def test_selection_rejects_ambiguous_or_invalid_names(self):
        for file, name in [("", ""), ("robots.yaml", "tb_ada"), ("", "ada")]:
            with self.subTest(file=file, name=name):
                with self.assertRaises(ValueError):
                    real_robot_names(file, name)

    def test_rejects_duplicate_names_and_sim_poses(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "robots.yaml"
            for content in [
                "- robot_name: tb_ada\n- robot_name: tb_ada\n",
                "- robot_name: tb_ada\n  x: 0\n  y: 0\n  yaw: 0\n",
            ]:
                path.write_text(content)
                with self.assertRaises(ValueError):
                    real_robot_names(str(path))

    def test_real_single_rviz(self):
        manager = rviz_configuration(LAB, {"tb_ada": "tb_ada"}, True, real=True)["Visualization Manager"]
        robot = next(d for d in manager["Displays"] if d["Class"] == "rviz_default_plugins/RobotModel")
        self.assertEqual(robot["TF Prefix"], "")
        tool = next(t for t in manager["Tools"] if t["Class"] == "rviz_default_plugins/SetInitialPose")
        self.assertEqual(tool["Topic"]["Value"], "/tb_ada/initialpose")

    def test_real_pair_rviz(self):
        names = {"A": "tb_ada", "B": "tb_alan"}
        manager = rviz_configuration(LAB, names, True, real=True)["Visualization Manager"]
        self.assertFalse(any(t["Class"] == "rviz_default_plugins/SetInitialPose" for t in manager["Tools"]))
        cameras = [d for d in manager["Displays"] if d["Class"] == "encoded_stream_rviz/CameraStream"]
        self.assertEqual([d["Observations Topic"] for d in cameras],
                         ["/tb_ada/vision/observations", "/tb_alan/vision/observations"])
        costmaps = [d["Topic"]["Value"] for d in manager["Displays"] if d["Name"].endswith("Global Costmap")]
        self.assertEqual(costmaps, ["/tb_ada/global_costmap/costmap", "/tb_alan/global_costmap/costmap"])
