"""The simulated sensor and RViz use the physical robot's encoded topic."""

import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

from sim_assets import prepare_robot
from sim_configuration import rviz_configuration


LAB = Path(__file__).resolve().parents[1]
SDF = """<sdf><model name="burger"><link name="base_link"/>
<plugin filename="libgazebo_ros_diff_drive.so"/></model></sdf>"""
URDF = '<robot name="burger"><link name="base_link"/></robot>'


class EncodedCameraTests(unittest.TestCase):
    def test_namespaced_streams_and_displays(self):
        names = {"A": "tb_ada", "B": "tb_alan"}
        displays = rviz_configuration(LAB, names, camera=True)["Visualization Manager"]["Displays"]
        cameras = [d for d in displays if d["Class"] == "encoded_stream_rviz/CameraStream"]
        self.assertEqual(len(cameras), len(names))
        for name, display in zip(names.values(), cameras, strict=True):
            sdf, _ = prepare_robot(SDF, URDF, name, camera_enabled=True)
            plugin = ET.fromstring(sdf).find(".//plugin[@filename='libgazebo_ros_camera.so']")
            self.assertEqual(plugin.findtext("ros/namespace"), "/" + name)
            self.assertEqual(plugin.findtext("frame_name"), name + "/camera_optical_frame")
            self.assertEqual(plugin.findtext("ros/remapping"), "camera/image_raw/ffmpeg:=camera/video_encoded")
            params = yaml.safe_load(Path(plugin.findtext("ros/parameters")).read_text())
            self.assertEqual(params["/**"]["ros__parameters"]["camera.image_raw.enable_pub_plugins"],
                             ["image_transport/ffmpeg"])
            self.assertTrue(display["Enabled"])
            self.assertEqual(display["Name"], "CameraStream")
            self.assertEqual(display["Topic"]["Value"], "")
            self.assertEqual(display["Observations Topic"], f"/{name}/vision/observations")

    def test_disabled_camera(self):
        sdf, _ = prepare_robot(SDF, URDF, "tb_ada", camera_enabled=False)
        self.assertIsNone(ET.fromstring(sdf).find(".//sensor[@type='camera']"))
        displays = rviz_configuration(LAB, {"A": "tb_ada"})["Visualization Manager"]["Displays"]
        self.assertFalse(any(d["Class"] == "encoded_stream_rviz/CameraStream" for d in displays))
