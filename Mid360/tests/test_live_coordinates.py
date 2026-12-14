import importlib.util
import math
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch


PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "scripts"))


@unittest.skipUnless(importlib.util.find_spec("rclpy"), "ROS Python environment required")
class LiveCoordinatesTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from live_coordinates import CoordinateDisplay, CoordinateState
        from nav_msgs.msg import Odometry

        cls.state_type = CoordinateState
        cls.display_type = CoordinateDisplay
        cls.message_type = Odometry

    def message(self, position=(0.0, 0.0, 0.0), yaw=0.0, quaternion=None, frame="map"):
        message = self.message_type()
        message.header.frame_id = frame
        message.pose.pose.position.x = float(position[0])
        message.pose.pose.position.y = float(position[1])
        message.pose.pose.position.z = float(position[2])
        if quaternion is None:
            half_yaw = math.radians(yaw) / 2
            quaternion = (0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw))
        orientation = message.pose.pose.orientation
        orientation.x, orientation.y, orientation.z, orientation.w = quaternion
        return message

    def test_waiting_and_origin(self):
        state = self.state_type()
        self.assertIsNone(state.horizontal_distance_cm)
        self.assertIsNone(state.distance_cm)
        self.assertIsNone(state.bearing_deg)
        self.assertIsNone(state.heading_deg)
        state.update(self.message((10.0, -20.0, 3.0), yaw=35.0), 1.0)
        self.assertEqual(state.position_cm, (0.0, 0.0, 0.0))
        self.assertEqual(state.horizontal_distance_cm, 0.0)
        self.assertEqual(state.distance_cm, 0.0)
        self.assertIsNone(state.bearing_deg)
        self.assertAlmostEqual(state.heading_deg, 0.0)

    def test_distances_use_relative_position_and_centimeters(self):
        state = self.state_type()
        state.update(self.message((10.0, -20.0, 3.0)), 1.0)
        state.update(self.message((13.0, -16.0, 4.2)), 2.0)
        self.assertAlmostEqual(state.horizontal_distance_cm, 500.0)
        self.assertAlmostEqual(state.distance_cm, math.sqrt(264400.0))
        self.assertAlmostEqual(state.bearing_deg, 53.13010235415598)

    def test_bearing_axes_and_quadrants(self):
        state = self.state_type()
        state.update(self.message(), 0.0)
        for x, y, expected in [(1, 0, 0), (1, 1, 45), (0, 1, 90),
                               (-1, 1, 135), (-1, 0, -180), (-1, -1, -135),
                               (0, -1, -90), (1, -1, -45)]:
            with self.subTest(x=x, y=y):
                state.update(self.message((x, y, 0.0)), 1.0)
                self.assertAlmostEqual(state.bearing_deg, expected)

    def test_vertical_motion_has_no_horizontal_bearing(self):
        state = self.state_type()
        state.update(self.message(), 0.0)
        state.update(self.message((0.0, 0.0, -2.0)), 1.0)
        self.assertEqual(state.horizontal_distance_cm, 0.0)
        self.assertEqual(state.distance_cm, 200.0)
        self.assertIsNone(state.bearing_deg)

    def test_distance_is_displacement_and_returns_to_zero(self):
        state = self.state_type()
        state.update(self.message(), 0.0)
        state.update(self.message((3.0, 4.0, 0.0)), 1.0)
        state.update(self.message(), 2.0)
        self.assertEqual(state.distance_cm, 0.0)
        self.assertIsNone(state.bearing_deg)

    def test_rotation_in_place_and_translation_have_separate_angles(self):
        state = self.state_type()
        state.update(self.message(yaw=35.0), 0.0)
        state.update(self.message(yaw=125.0), 1.0)
        self.assertAlmostEqual(state.heading_deg, 90.0)
        self.assertEqual(state.distance_cm, 0.0)
        self.assertIsNone(state.bearing_deg)
        state.update(self.message((0.0, 2.0, 0.0), yaw=125.0), 2.0)
        self.assertAlmostEqual(state.heading_deg, 90.0)
        self.assertAlmostEqual(state.bearing_deg, 90.0)
        state.update(self.message((2.0, 0.0, 0.0), yaw=125.0), 3.0)
        self.assertAlmostEqual(state.heading_deg, 90.0)
        self.assertAlmostEqual(state.bearing_deg, 0.0)

    def test_heading_wraps_across_180_degrees(self):
        for initial, current, expected in [(170, -170, 20), (-170, 170, -20),
                                           (0, 180, -180)]:
            with self.subTest(initial=initial, current=current):
                state = self.state_type()
                state.update(self.message(yaw=initial), 0.0)
                state.update(self.message(yaw=current), 1.0)
                self.assertAlmostEqual(state.heading_deg, expected)

    def test_nonunit_quaternion_is_normalized(self):
        state = self.state_type()
        state.update(self.message(), 0.0)
        scale = 4.0 * math.sqrt(0.5)
        state.update(self.message(quaternion=(0.0, 0.0, scale, scale)), 1.0)
        self.assertAlmostEqual(state.heading_deg, 90.0)

    def test_invalid_orientation_keeps_position_available(self):
        state = self.state_type()
        state.update(self.message(yaw=10.0), 0.0)
        for quaternion in [(0.0, 0.0, 0.0, 0.0), (math.nan, 0.0, 0.0, 1.0),
                           (0.0, math.inf, 0.0, 1.0),
                           (0.0, math.sqrt(0.5), 0.0, math.sqrt(0.5))]:
            with self.subTest(quaternion=quaternion):
                state.update(self.message((3.0, 4.0, 0.0), quaternion=quaternion), 1.0)
                self.assertIsNone(state.heading_deg)
                self.assertAlmostEqual(state.distance_cm, 500.0)
                self.assertFalse(state.invalid)
        state.update(self.message(yaw=40.0), 2.0)
        self.assertAlmostEqual(state.heading_deg, 30.0)

    def test_heading_uses_first_valid_orientation(self):
        state = self.state_type()
        state.update(self.message(quaternion=(0.0, 0.0, 0.0, 0.0)), 0.0)
        self.assertIsNone(state.origin_yaw_deg)
        state.update(self.message((1.0, 0.0, 0.0), yaw=80.0), 1.0)
        self.assertAlmostEqual(state.heading_deg, 0.0)
        self.assertEqual(state.distance_cm, 100.0)
        state.update(self.message(yaw=110.0), 2.0)
        self.assertAlmostEqual(state.heading_deg, 30.0)

    def test_invalid_position_and_changed_frame_preserve_last_values(self):
        state = self.state_type()
        state.update(self.message(), 0.0)
        state.update(self.message((1.0, 1.0, 0.0), yaw=30.0), 1.0)
        previous = (state.position_cm, state.heading_deg, state.updated_at)
        for message in [self.message((math.nan, 0.0, 0.0), yaw=90.0),
                        self.message((2.0, 3.0, 0.0), yaw=90.0, frame="other")]:
            state.update(message, 2.0)
            self.assertTrue(state.invalid)
            self.assertEqual((state.position_cm, state.heading_deg, state.updated_at),
                             previous)
        state.update(self.message((0.0, 1.0, 0.0), yaw=90.0), 3.0)
        self.assertFalse(state.invalid)
        self.assertAlmostEqual(state.bearing_deg, 90.0)

    def test_every_algorithm_displays_polar_values_and_has_its_own_origin(self):
        from algorithm_catalog import ALGORITHMS

        states = {}
        for index, name in enumerate(ALGORITHMS):
            state = self.state_type()
            state.update(self.message((index, index, index), yaw=index * 10.0), 0.0)
            state.update(self.message((index + 3, index + 4, index + 1.2),
                                      yaw=index * 10.0 + 45.0), 1.0)
            states[name] = state
            self.assertAlmostEqual(state.heading_deg, 45.0)
            self.assertAlmostEqual(state.distance_cm, math.sqrt(264400.0))
        display = SimpleNamespace(states=states, inputs={}, sensor_lag=lambda *_: None)
        lines = self.display_type.lines(display, 1.0)
        self.assertEqual(sum("水平距离   500.00 cm   距原点(3D)   514.20 cm" in line
                             for line in lines), len(ALGORITHMS))
        self.assertEqual(sum("方位角     +53.13°   朝向偏航     +45.00°" in line
                             for line in lines), len(ALGORITHMS))
        self.assertTrue(any("数据延迟" in line for line in lines))

    def test_fixed_map_mode_and_path_are_visible(self):
        display = SimpleNamespace(
            states={"fast_livo2_manual_map": self.state_type()}, inputs={},
            map_inputs={"fast_livo2_manual_map": "/data/clean.map"},
            sensor_lag=lambda *_: None,
        )
        lines = self.display_type.lines(display, 1.0)
        self.assertIn("地图模式   固定地图定位", lines)
        self.assertIn("地图文件   /data/clean.map", lines)
        display.map_inputs = {}
        self.assertIn("地图模式   实时建图", self.display_type.lines(display, 1.0))


@unittest.skipUnless(importlib.util.find_spec("rclpy"), "ROS Python environment required")
class MapperEnvironmentTests(unittest.TestCase):
    def setUp(self):
        from live_coordinates import mapper_environment, Processes

        self.mapper_environment = mapper_environment
        self.processes_type = Processes
        self.environment = {
            "LIVO_FIXED_MAP_INPUT": "/data/stale.map",
            "LIVO_FIXED_MAP_OUTPUT": "/data/output.map",
            "LIVO_OBSERVATIONS_OUTPUT": "/data/observations.bin",
            "ROS_DOMAIN_ID": "185",
            "PATH": os.environ["PATH"],
        }

    def test_baseline_ignores_all_inherited_map_settings(self):
        for name in ("fast_livo2", "fast_lio", "fast_lio_weighted"):
            with self.subTest(name=name):
                result = self.mapper_environment(name, self.environment)
                self.assertFalse(any(key.startswith("LIVO_FIXED_MAP") or
                                     key == "LIVO_OBSERVATIONS_OUTPUT" for key in result))
                self.assertEqual(result["ROS_DOMAIN_ID"], "185")
                self.assertEqual(result["PATH"], self.environment["PATH"])
        self.assertEqual(self.environment["LIVO_FIXED_MAP_INPUT"], "/data/stale.map")

    def test_manual_algorithms_keep_legacy_environment(self):
        for name in ("fast_livo2_manual_map", "fast_livo2_manual_weighted"):
            with self.subTest(name=name):
                result = self.mapper_environment(name, self.environment)
                for key, value in self.environment.items():
                    self.assertEqual(result[key], value)
                self.assertEqual(result["LIVO_SENSOR_ODOM_TIME"], "1")

    def test_explicit_map_overrides_input_and_disables_recording(self):
        for name in ("fast_livo2", "fast_livo2_manual_map", "fast_livo2_manual_weighted"):
            with self.subTest(name=name):
                result = self.mapper_environment(name, self.environment, Path("/data/clean.map"))
                self.assertEqual(result["LIVO_FIXED_MAP_INPUT"], "/data/clean.map")
                self.assertNotIn("LIVO_FIXED_MAP_OUTPUT", result)
                self.assertNotIn("LIVO_OBSERVATIONS_OUTPUT", result)
                self.assertEqual(result["LIVO_SENSOR_ODOM_TIME"], "1")
        with self.assertRaises(ValueError):
            self.mapper_environment("fast_lio", self.environment, Path("/data/clean.map"))

    def test_processes_pass_the_filtered_environment_to_children(self):
        for name, fixed_map, expected in (
            ("fast_livo2", None, None),
            ("fast_livo2_manual_map", None, "/data/stale.map"),
            ("fast_livo2", Path("/data/clean.map"), "/data/clean.map"),
            ("driver", Path("/data/clean.map"), None),
            ("converter", None, None),
        ):
            with self.subTest(name=name, fixed_map=fixed_map), tempfile.TemporaryDirectory() as directory:
                processes = self.processes_type(Path(directory), fixed_map)
                processes.environment = dict(self.environment)
                with patch("live_coordinates.subprocess.Popen") as popen:
                    processes.start(name, ["example"])
                environment = popen.call_args.kwargs["env"]
                self.assertEqual(environment.get("LIVO_FIXED_MAP_INPUT"), expected)
                if name != "fast_livo2_manual_map":
                    self.assertNotIn("LIVO_FIXED_MAP_OUTPUT", environment)
                    self.assertNotIn("LIVO_OBSERVATIONS_OUTPUT", environment)


if __name__ == "__main__":
    unittest.main()
