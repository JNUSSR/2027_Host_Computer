"""Run inside the sourced WSL ROS environment."""

import json
import asyncio
import math
from pathlib import Path
import sys
import tempfile
import unittest
import time
import struct
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    import rclpy
    from nav_msgs.msg import Odometry
    from wsl_backend import DesktopService, EventLog, ROOT, TelemetryNode, _write_config, normalize_task
    from sensor_msgs.msg import Imu, PointCloud2, PointField
except ImportError:
    rclpy = None
from configuration import get_nested


@unittest.skipIf(rclpy is None, "需要 WSL ROS 环境")
class BackendTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_units_and_validation(self):
        with tempfile.TemporaryDirectory() as directory:
            destination = Path(directory) / "config.yaml"
            document = _write_config(
                "/**:\n  ros__parameters:\n    preprocess:\n      blind: 10.00\n    lio:\n      beam_err: 0.15\n",
                destination, None, "livo2")
            self.assertAlmostEqual(get_nested(document, "preprocess.blind"), .1)
            self.assertEqual(get_nested(document, "lio.beam_err"), .15)
            with self.assertRaises(ValueError):
                normalize_task({"kind": "record", "bag_name": "test"})
            with self.assertRaises(ValueError):
                normalize_task({"kind": "live", "algorithm": "fast_lio",
                    "params_yaml": "/**:\n  ros__parameters:\n    filter_size_surf: -1\n"})
            cloud = Path(directory) / "map.pcd"
            cloud.write_text("FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nPOINTS 1\nDATA ascii\n0 0 0\n")
            fixed_map = Path(directory) / "clean.map"
            fixed_map.write_bytes(struct.pack("<IdQ", 0x4C563232, .5, 1))
            task = {"kind": "fixed_map", "algorithm": "fast_livo2_manual_map",
                    "fixed_map": str(fixed_map), "display_pcd": str(cloud)}
            self.assertEqual(normalize_task(task)["fixed_map"], str(fixed_map))
            fixed_map.write_bytes(struct.pack("<IdQ", 0x4C563232, 1., 1))
            with self.assertRaisesRegex(ValueError, "体素大小"):
                normalize_task(task)
            fixed_map.write_bytes(b"bad")
            with self.assertRaisesRegex(ValueError, "文件头"):
                normalize_task(task)

    def test_initial_yaw_and_invalid_pose(self):
        node = TelemetryNode()
        try:
            node.configure_task({"kind": "live", "algorithm": "fast_livo2"})
            message = Odometry()
            message.header.frame_id = "camera_init"
            message.pose.pose.orientation.z = math.sqrt(.5)
            message.pose.pose.orientation.w = math.sqrt(.5)
            node.receive_odom("fast_livo2", message)
            message.pose.pose.position.y = 1.0
            node.receive_odom("fast_livo2", message)
            result = node.snapshot("STARTING", {}, None, [])
            pose = result["local_pose"]
            self.assertEqual(pose["x_cm"], 100)
            self.assertAlmostEqual(pose["y_cm"], 0)
            self.assertTrue(pose["valid"])
            message.pose.pose.position.y = math.nan
            node.receive_odom("fast_livo2", message)
            self.assertFalse(node.snapshot("STARTING", {}, None, [])["local_pose"]["valid"])
            node.configure_task(None)
            result = node.snapshot("STOPPED", {}, None, [])
            self.assertEqual(result["local_pose"]["x_cm"], 100)
            self.assertFalse(result["local_pose"]["valid"])
            json.dumps(result, allow_nan=False)
            self.assertEqual(node._frequency([1, 1.1, 1.2], 3), 0)
        finally:
            node.destroy_node()

    def test_mapper_legacy_config_writes_ros_integer(self):
        import yaml
        fallback = ROOT / "algorithms/fast_livo2/config/mid360_only.yaml"
        text = "# MID360 desktop units cm and deg\n" + fallback.read_text(encoding="utf-8").replace(
            "half_map_size: 100", "half_map_size: 10000.0")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "effective.yaml"
            _write_config(text, path, fallback, "livo2")
            saved = yaml.safe_load(path.read_text())
            self.assertEqual(get_nested(saved, "local_map.half_map_size"), 100)
            self.assertIsInstance(get_nested(saved, "local_map.half_map_size"), int)
            with self.assertRaisesRegex(ValueError, "half_map_size.*整数"):
                _write_config(text.replace("10000.0", "100.5"), path, fallback, "livo2")

    def test_cloud_projection(self):
        node = TelemetryNode()
        try:
            node.configure_task({"kind": "live", "algorithm": "fast_lio"})
            odometry = Odometry()
            odometry.header.frame_id = "camera_init"
            odometry.pose.pose.orientation.w = math.sqrt(.5)
            odometry.pose.pose.orientation.z = math.sqrt(.5)
            node.receive_odom("fast_lio", odometry)
            cloud = PointCloud2()
            cloud.height, cloud.width = 1, 1
            cloud.point_step, cloud.row_step = 12, 12
            cloud.fields = [PointField(name=name, offset=index * 4, datatype=7, count=1)
                            for index, name in enumerate(("x", "y", "z"))]
            cloud.data = struct.pack("<fff", 0, 1, 2)
            node.receive_cloud("fast_lio", cloud)
            import base64
            x, y = struct.unpack("<ff", base64.b64decode(node.cloud["points_cm_b64"]))
            self.assertAlmostEqual(x, 100)
            self.assertAlmostEqual(y, 0)
        finally:
            node.destroy_node()

    def test_idle_and_stopped_tasks_have_no_sensor_subscriptions(self):
        node = TelemetryNode()
        try:
            self.assertEqual(list(node.subscriptions), [])
            for algorithm in ("fast_livo2", "fast_lio"):
                node.configure_task({"kind": "live", "algorithm": algorithm})
                self.assertEqual(len(list(node.subscriptions)), 6)
                self.assertEqual(len(node.odom_subscriptions), 2)
                node.configure_task(None)
                self.assertEqual(list(node.subscriptions), [])
                self.assertEqual(node.odom_subscriptions, [])
                self.assertEqual(node.owned_subscriptions, [])
            node.configure_task(None)
            self.assertEqual(list(node.subscriptions), [])
        finally:
            node.destroy_node()

    def test_pcd_localization_has_no_unused_registered_cloud_subscription(self):
        node = TelemetryNode()
        try:
            for task in (
                    {"kind": "pcd_map", "algorithm": "fast_livo2"},
                    {"kind": "replay", "pipeline_kind": "pcd_map",
                     "algorithm": "fast_livo2"}):
                with self.subTest(task=task):
                    node.configure_task(task)
                    topics = {subscription.topic_name for subscription in node.subscriptions}
                    self.assertEqual(len(topics), 5)
                    self.assertIn("/mid360_live/fastlivo2/odom", topics)
                    self.assertIn("/mid360_localization/map_pose", topics)
                    self.assertIn("/mid360_localization/status", topics)
                    self.assertIn("/livox/lidar", topics)
                    self.assertIn("/livox/imu", topics)
                    self.assertFalse(any(topic.endswith("/cloud_registered") for topic in topics))
                    node.configure_task(None)
                    self.assertEqual(list(node.subscriptions), [])
            node.configure_task({"kind": "live", "algorithm": "fast_livo2"})
            self.assertEqual(len(node.odom_subscriptions), 2)
        finally:
            node.destroy_node()

    def test_sensor_lag_uses_message_timestamps_and_stopped_counts_freeze(self):
        node = TelemetryNode()
        try:
            node.configure_task({"kind": "replay", "algorithm": "fast_livo2"})
            imu = Imu()
            imu.header.stamp.sec = 100
            node.receive_imu(imu)
            odom = Odometry()
            odom.header.stamp.sec = 88
            odom.pose.pose.orientation.w = 1.
            node.receive_odom("fast_livo2", odom)
            result = node.snapshot("PLAYING", {}, None, [])
            self.assertEqual(result["metrics"]["sensor_lag_s"], 12)
            self.assertLess(result["local_pose"]["age_s"], 1)
            self.assertFalse(result["local_pose"]["valid"])
            self.assertEqual(result["reason"], "算法数据积压")
            odom.header.stamp.sec = 100
            node.receive_odom("fast_livo2", odom)
            self.assertTrue(node.snapshot("PLAYING", {}, None, [])["local_pose"]["valid"])
            node.configure_task(None)
            node.receive_imu(imu)
            node.receive_lidar(None)
            result = node.snapshot("STOPPED", {}, None, [])
            self.assertEqual(result["inputs"]["imu"]["count"], 1)
            self.assertEqual(result["inputs"]["lidar"]["count"], 0)
        finally:
            node.destroy_node()

    def test_validation_keeps_event_loop_responsive(self):
        async def check():
            service = DesktopService(ROOT, "test")
            pulses = []
            completed = []
            def slow_normalize(payload):
                time.sleep(.3)
                completed.append(True)
                return dict(payload)
            async def pulse():
                for _ in range(10):
                    pulses.append(bool(completed))
                    await asyncio.sleep(.02)
            with tempfile.TemporaryDirectory() as directory, patch(
                    "wsl_backend.normalize_task", side_effect=slow_normalize):
                await asyncio.gather(
                    service.command("validate", {"kind": "live", "log_directory": directory}),
                    pulse())
            self.assertIn(False, pulses)
        asyncio.run(check())

    def test_event_log_records_source_time(self):
        events = EventLog(maxlen=2)
        events.append("任务已停止")
        self.assertRegex(events[0], r"^\d{2}:\d{2}:\d{2}\.\d{3}  任务已停止$")

    def test_stop_does_not_report_process_error(self):
        async def check():
            service = DesktopService(ROOT, "test")
            service.node = TelemetryNode()
            service.task = {"kind": "live", "algorithm": "fast_livo2"}
            class Processes:
                children = [("pipeline", SimpleNamespace(poll=lambda: 0), Path("/unused"))]
                def stop(self, _timeout):
                    time.sleep(.3)
            service.processes = Processes()
            stop = asyncio.create_task(service.stop_task())
            await asyncio.sleep(.01)
            monitor = asyncio.create_task(service.broadcaster())
            await stop
            service.shutdown_requested = True
            await monitor
            self.assertEqual(service.process_state, "STOPPED")
            self.assertFalse(any("进程已退出" in line for line in service.events))
            service.node.destroy_node()
        asyncio.run(check())


if __name__ == "__main__":
    unittest.main()
