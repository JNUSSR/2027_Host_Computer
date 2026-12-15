import importlib.util
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "scripts"))


@unittest.skipUnless(importlib.util.find_spec("rclpy"), "ROS Python environment required")
class LocalizationTests(unittest.TestCase):
    def setUp(self):
        import localize
        import yaml
        self.module = localize
        self.yaml = yaml
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name)
        (self.directory / "map.pcd").touch()
        self.values = yaml.safe_load(localize.TEMPLATE.read_text())
        self.parameters = self.values["/**"]["ros__parameters"]
        self.parameters["map_pcd"] = "map.pcd"
        self.path = self.directory / "run.yaml"

    def load(self):
        self.path.write_text(self.yaml.safe_dump(self.values))
        return self.module.load_config(self.path)

    def test_map_path_relative_to_config(self):
        loaded = self.load()
        self.assertEqual(loaded["map_pcd"], str(self.directory / "map.pcd"))
        self.assertEqual(loaded["initial_pose.yaw_deg"], 0)

    def test_reject_bad_config(self):
        for key, value in (("rate", math.nan), ("min_inliers", 2),
                           ("fine_leaf", 1.0), ("timeout", True),
                           ("map_pcd", "missing.pcd"), ("unexpected", 1)):
            with self.subTest(key=key):
                old = dict(self.parameters)
                self.parameters[key] = value
                with self.assertRaises((ValueError, OSError)):
                    self.load()
                self.parameters.clear()
                self.parameters.update(old)

    def test_initial_pose_must_be_explicit(self):
        del self.parameters["initial_pose"]["yaw_deg"]
        with self.assertRaises(ValueError):
            self.load()

    def test_integer_written_for_double_is_normalized(self):
        self.parameters["initial_pose"]["x"] = 1
        self.parameters["rate"] = 2
        loaded = self.load()
        self.assertIsInstance(loaded["initial_pose.x"], float)
        self.assertIsInstance(loaded["rate"], float)

    def test_absolute_pose_display_and_loss(self):
        import rclpy
        from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
        from geometry_msgs.msg import PoseStamped
        rclpy.init()
        display = self.module.LocalizationDisplay(1)
        try:
            message = DiagnosticArray()
            status = DiagnosticStatus(name="mid360_map_localization")
            status.values = [KeyValue(key="state", value="TRACKING")]
            message.status = [status]
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.pose.position.x = 12.5
            pose.pose.orientation.w = 1.0
            with patch("localize.time.monotonic", return_value=10):
                display.receive_status(message)
                display.receive_pose(pose)
            self.assertTrue(display.map_valid(10.1))
            self.assertTrue(any("+12.500" in line for line in display.lines(10.1)))
            self.assertFalse(display.map_valid(11.1))
            status.values[0].value = "LOST"
            display.receive_status(message)
            self.assertIsNone(display.map_pose)
            self.assertFalse(display.map_valid(10.1))
        finally:
            display.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    unittest.main()
