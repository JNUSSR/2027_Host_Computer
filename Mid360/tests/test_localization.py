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
                           ("fine_leaf_cm", 100.0), ("timeout", True),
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
        self.parameters["initial_pose"]["x_cm"] = 1
        self.parameters["rate"] = 2
        loaded = self.load()
        self.assertIsInstance(loaded["initial_pose.x_cm"], float)
        self.assertIsInstance(loaded["rate"], float)

    def test_centimeter_config_keeps_values_and_rejects_meter_keys(self):
        self.parameters["initial_pose"].update(x_cm=105.80, y_cm=-50.20, z_cm=1.20)
        loaded = self.load()
        self.assertEqual(loaded["initial_pose.x_cm"], 105.80)
        self.assertEqual(loaded["initial_pose.y_cm"], -50.20)
        self.assertEqual(loaded["fine_leaf_cm"], 12.00)
        self.parameters["initial_pose"]["x"] = 1.058
        with self.assertRaisesRegex(ValueError, "旧配置使用米"):
            self.load()

    def test_config_yaml_retains_two_decimals_and_small_thresholds(self):
        self.parameters["initial_pose"]["x_cm"] = 105.80
        text = self.module.config_yaml(self.values)
        self.assertIn("x_cm: 105.80", text)
        self.assertIn("y_cm: 0.00", text)
        self.assertIn("fine_leaf_cm: 12.00", text)
        self.assertEqual(self.yaml.safe_load(text)["/**"]["ros__parameters"]
                         ["min_geometry_ratio"], 0.001)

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
            status.values.append(KeyValue(key="rmse_cm", value="4.66"))
            message.status = [status]
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.pose.position.x = 1.058
            pose.pose.position.y = -0.502
            pose.pose.position.z = 0.012
            pose.pose.orientation.w = 1.0
            with patch("localize.time.monotonic", return_value=10):
                display.receive_status(message)
                display.receive_pose(pose)
            self.assertTrue(display.map_valid(10.1))
            lines = display.lines(10.1)
            self.assertIn("地图绝对位置   X +105.80   Y -50.20   Z +1.20 cm", lines)
            self.assertIn("残差 cm    4.66", lines)
            self.assertAlmostEqual(display.map_pose.pose.position.x, 1.058)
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
