import base64
import json
import math
import os
from pathlib import Path
import struct
import sys
import time
import tempfile
import unittest
from types import SimpleNamespace

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from PySide6.QtCore import QStandardPaths, QProcess
from PySide6.QtNetwork import QHostAddress, QTcpServer
from PySide6.QtGui import QFontDatabase
from PySide6.QtWidgets import QApplication
from main import MainWindow
from configuration import get_nested, parse_parameter_yaml
from client import BackendClient
from main import PROJECT

APP = QApplication.instance() or QApplication([])
APP.setApplicationName("MID360DesktopTests")
QStandardPaths.setTestModeEnabled(True)
for name in ("msyh.ttc", "msyhbd.ttc"):
    path = Path("C:/Windows/Fonts") / name
    if path.is_file():
        QFontDatabase.addApplicationFont(str(path))


class GuiTests(unittest.TestCase):
    def setUp(self):
        self.window = MainWindow(connect=False)
        self.window.show()
        APP.processEvents()

    def tearDown(self):
        self.window.allow_close = True
        self.window.close()
        self.window.deleteLater()
        APP.processEvents()

    def choose(self, widget, data):
        index = widget.findData(data)
        self.assertGreaterEqual(index, 0)
        widget.setCurrentIndex(index)
        APP.processEvents()

    def test_modes_yaml_and_session(self):
        w = self.window
        for mode in ("live", "fixed_map", "pcd_map", "replay", "record", "live"):
            self.choose(w.task_mode, mode)
            self.assertEqual(w.task_payload()["kind"], mode)
        self.choose(w.task_mode, "pcd_map")
        w.path_fields["map_pcd"].setText("F:/data/map.pcd")
        field = next(field for key, field, _ in w.form_bindings if key == "initial_pose.x_cm")
        field.setValue(123.45)
        w.tabs.setCurrentIndex(1)
        self.assertEqual(get_nested(parse_parameter_yaml(w.yaml_editor.toPlainText()), "initial_pose.x_cm"), 123.45)
        w.yaml_editor.setPlainText(w.yaml_editor.toPlainText().replace("123.45", "456.78"))
        w.tabs.setCurrentIndex(0)
        state = w.session_state()
        self.choose(w.task_mode, "live")
        w.apply_session(json.loads(json.dumps(state)))
        self.assertEqual(w.path_fields["map_pcd"].text(), "F:/data/map.pcd")
        self.assertEqual(get_nested(parse_parameter_yaml(w.task_payload()["config_yaml"]), "initial_pose.x_cm"), 456.78)

    def test_quality_stale_display_and_reference(self):
        w = self.window
        task = {"kind": "fixed_map", "reference_enabled": True,
                "reference_pose": {"x_cm": 10, "y_cm": 20, "z_cm": 0, "yaw_deg": 90}}
        data = {"task": task, "state": "TRACKING", "local_pose": {
            "x_cm": 100, "y_cm": 0, "z_cm": 0, "yaw_deg": 0, "valid": True,
            "age_s": 0, "trace": [[0, 0, 0], [100, 0, 0]]},
            "metrics": {"rmse_cm": 4.25}, "inputs": {}, "events": [], "playback": {}}
        w.on_telemetry(data)
        self.assertEqual(w.canvas.pose["x_cm"], 10)
        self.assertEqual(w.canvas.pose["y_cm"], 120)
        self.assertIn("仅显示变换", w.canvas.frame)
        self.assertEqual(w.plots["rmse_cm"].samples[-1], 4.25)
        w.last_received -= 3
        w.refresh_age()
        self.assertFalse(w.canvas.valid)
        self.assertEqual(w.canvas.pose["y_cm"], 120)
        w.on_telemetry({"task": None, "state": "STOPPED", "metrics": {}, "inputs": {}})
        self.assertEqual(w.canvas.pose["y_cm"], 120)
        self.assertFalse(w.canvas.valid)
        self.assertEqual(w.metric_labels["rmse_cm"].text(), "不可用")
        self.assertNotIn("s 前", w.pose_age.text())
        self.assertIn("已停止", w.pose_age.text())
        for widget in w.input_labels.values():
            self.assertNotIn("s 前", widget.text())
            self.assertIn("已停止", widget.text())

    def test_running_ages_and_delayed_transport(self):
        w = self.window
        data = {"task": {"kind": "live"}, "state": "WAITING",
                "process_state": "STARTING", "transport_age_s": 10,
                "local_pose": {"x_cm": 1, "y_cm": 0, "z_cm": 0,
                              "yaw_deg": 0, "valid": True, "age_s": .1},
                "inputs": {"imu": {"age_s": .2, "hz": 200, "count": 12, "valid": True}}}
        w.on_telemetry(data)
        self.assertFalse(w.canvas.valid)
        self.assertIn("10.", w.pose_age.text())
        self.assertIn("s 前", w.input_labels["imu"].text())
        self.assertIn("0.00 Hz", w.input_labels["imu"].text())
        w.on_telemetry(dict(data, task=None, state="ERROR", process_state="ERROR"))
        w.last_received -= 20
        w.refresh_age()
        self.assertNotIn("s 前", w.pose_age.text())
        self.assertNotIn("s 前", w.input_labels["imu"].text())

    def test_socket_batch_uses_latest_snapshot_and_keeps_responses(self):
        client = BackendClient(PROJECT)
        messages = [
            {"type": "telemetry", "data": {"sequence": 1, "events": ["start"]}},
            {"type": "response", "id": "1", "ok": True, "data": {"stopped": True}},
            {"type": "telemetry", "data": {"sequence": 2, "events": ["stop"]}},
        ]
        client.buffer = b"".join((json.dumps(message) + "\n").encode() for message in messages)
        client.pending["1"] = ("stop", 100)
        frames, responses = [], []
        client.telemetry.connect(frames.append)
        client.response.connect(lambda *args: responses.append(args))
        client.read_socket()
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0]["sequence"], 2)
        self.assertEqual(frames[0]["events"], ["start", "stop"])
        self.assertEqual(responses[0][0], "stop")

    def test_backend_event_time_is_preserved_and_duplicates_are_ignored(self):
        event = "14:43:57.123  任务进程已启动"
        data = {"task": None, "state": "STOPPED", "events": [event]}
        self.window.on_telemetry(data)
        self.window.on_telemetry(data)
        lines = self.window.logs.toPlainText().splitlines()
        self.assertEqual(lines.count(event), 1)

    def test_invalid_yaml_stays_editable(self):
        w = self.window
        w.tabs.setCurrentIndex(1)
        w.yaml_editor.setPlainText("/**: [")
        w.tabs.setCurrentIndex(0)
        self.assertEqual(w.tabs.currentIndex(), 1)
        self.assertFalse(w.tabs.signalsBlocked())
        self.assertEqual(w.yaml_editor.toPlainText(), "/**: [")
        w.yaml_editor.setPlainText(w.default_yaml())
        w.tabs.setCurrentIndex(0)
        self.assertEqual(w.tabs.currentIndex(), 0)

    def test_restore_legacy_livo2_configuration(self):
        w = self.window
        self.choose(w.task_mode, "live")
        self.choose(w.algorithm, "fast_livo2")
        state = w.session_state()
        state["yaml"] = w.default_yaml().replace("# schema_version 2\n", "").replace(
            "half_map_size: 100", "half_map_size: 10000.0")
        w.apply_session(state)
        config = parse_parameter_yaml(w.task_payload()["params_yaml"])
        self.assertEqual(get_nested(config, "local_map.half_map_size"), 100)
        self.assertIsInstance(get_nested(config, "local_map.half_map_size"), int)
        self.assertIn("已修复旧版配置", w.logs.toPlainText())
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "legacy.yaml"
            path.write_text(state["yaml"], encoding="utf-8")
            w.import_yaml(path)
            config = parse_parameter_yaml(w.task_payload()["params_yaml"])
            self.assertEqual(get_nested(config, "local_map.half_map_size"), 100)

    def test_shutdown_reconnects_and_sends_request(self):
        client = BackendClient(PROJECT)
        server = QTcpServer()
        self.assertTrue(server.listen(QHostAddress.SpecialAddress.LocalHost, 0))
        client.port = server.serverPort()
        client.process = SimpleNamespace(state=lambda: QProcess.ProcessState.Running)
        client.shutdown()
        deadline = time.monotonic() + 3
        while not server.hasPendingConnections() and time.monotonic() < deadline:
            APP.processEvents()
        peer = server.nextPendingConnection()
        self.assertIsNotNone(peer)
        peer.write(b'{"type":"authenticated"}\n')
        received = b""
        while time.monotonic() < deadline and b'"command": "shutdown"' not in received:
            APP.processEvents()
            received += bytes(peer.readAll())
        self.assertIn(b'"command": "shutdown"', received)
        client.closing = False
        client.process = SimpleNamespace(state=lambda: QProcess.ProcessState.NotRunning)
        client.socket.abort()
        peer.abort()
        server.close()

    def test_responsive_screenshots(self):
        w = self.window
        points = [(x, y) for x in range(-5, 6) for y in (-2, 2)]
        w.canvas.set_map({"bounds_m": [-5, -2, 5, 2], "points_f32_b64":
            base64.b64encode(b"".join(struct.pack("<ff", x, y) for x, y in points)).decode()})
        w.on_telemetry({"task": {"kind": "pcd_map"}, "state": "TRACKING",
            "log_directory": "/mnt/f/Visual_Studying/mid360_data/desktop_validation/qt_real_bag_final/mid360_desktop_20261217_130819_775",
            "map_pose": {"x_cm": 105.58, "y_cm": -50.24, "z_cm": 1.23, "yaw_deg": 30,
                         "age_s": .1, "valid": True},
            "inputs": {"lidar": {"hz": 10, "valid": True, "age_s": .02, "count": 100},
                       "imu": {"hz": 200, "valid": True, "age_s": .01, "count": 2000}},
            "metrics": {"rmse_cm": 4.25, "inlier_ratio": .92, "processing_ms": 85, "sensor_lag_s": .12}})
        output = Path(os.environ.get("MID360_TEST_OUTPUT", str(Path.home() / "mid360_desktop_test")))
        output.mkdir(parents=True, exist_ok=True)
        for width, height in [(1440, 920), (1080, 720)]:
            w.resize(width, height)
            APP.processEvents()
            self.assertGreater(w.canvas.width(), 350)
            self.assertGreater(w.canvas.height(), 290)
            for widget in w.metric_labels.values():
                self.assertGreaterEqual(widget.height(), widget.fontMetrics().height())
            sidebar = w.run_log_label.parentWidget()
            self.assertLessEqual(sidebar.width(), sidebar.parentWidget().width())
            self.assertLessEqual(w.resume_button.geometry().right(), sidebar.width())
            self.assertTrue(w.grab().save(str(output / f"desktop_{width}.png")))


if __name__ == "__main__":
    unittest.main()
