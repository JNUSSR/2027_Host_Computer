"""Drive the real Qt window against WSL using an existing bag and PCD map."""

import argparse
import json
import os
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from PySide6.QtCore import QStandardPaths, QTimer
from PySide6.QtGui import QFont, QFontDatabase
from PySide6.QtWidgets import QApplication
from configuration import dump_parameter_yaml
from main import MainWindow


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--bag", required=True)
    parser.add_argument("--map", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    app = QApplication([])
    app.setApplicationName("MID360DesktopIntegration")
    QStandardPaths.setTestModeEnabled(True)
    font = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts/msyh.ttc"
    if font.is_file():
        QFontDatabase.addApplicationFont(str(font))
    app.setFont(QFont("Microsoft YaHei UI", 9))
    window = MainWindow(connect=False)
    config = {"/**": {"ros__parameters": {
        "map_pcd": args.map, "initialization_mode": "manual",
        "initial_pose": {"x_cm": 0., "y_cm": 0., "z_cm": 0., "yaw_deg": 0.}}}}
    task = {"kind": "replay", "pipeline": "pcd_map", "algorithm": "fast_livo2",
            "driver": False, "log_directory": str(args.output), "bag_path": args.bag,
            "playback_rate": .25}
    window.apply_session({"task": task, "yaml": dump_parameter_yaml(config)})
    window.show()
    state = {"phase": "connect", "success": False}
    started = time.monotonic()

    def save_report():
        (args.output / "gui-report.json").write_text(json.dumps(state, indent=2), encoding="utf-8")

    def connection(connected, _text):
        if connected and state["phase"] == "connect":
            state["phase"] = "start"
            window.start_task()
        elif connected and state["phase"] == "reconnecting":
            state["reconnect"] = True
            state["phase"] = "capture"

    def response(command, ok, data):
        if not ok:
            state["error"] = str(data)
            save_report()
            window.close()
        elif command == "start":
            state["phase"] = "tracking"
            window.client.request("playback", {"action": "resume"})
        elif command == "stop" and state["phase"] == "stop":
            state["success"] = True
            state["phase"] = "shutdown"
            save_report()
            window.close()

    def telemetry(data):
        if state["phase"] == "tracking" and data.get("map_pose") and data["map_pose"].get("valid"):
            if window.canvas.points:
                state["phase"] = "reconnecting"
                window.client.socket.abort()
        if state["phase"] == "capture" and data.get("map_pose") and data["map_pose"].get("valid"):
            state["phase"] = "stop"
            state["map_pose"] = data["map_pose"]
            state["projection_points"] = len(window.canvas.points)
            state["quality_samples"] = len(window.plots["rmse_cm"].samples)
            for width, height in ((1440, 920), (1080, 720)):
                window.resize(width, height)
                app.processEvents()
                window.grab().save(str(args.output / f"real-bag-{width}.png"))
            window.request_stop()

    def timeout():
        if time.monotonic() - started > 300 and state["phase"] != "shutdown":
            state["timed_out_phase"] = state["phase"]
            state["error"] = "GUI integration timeout"
            state["phase"] = "shutdown"
            save_report()
            window.close()

    timer = QTimer()
    timer.timeout.connect(timeout)
    timer.start(1000)
    window.client.connection.connect(connection)
    window.client.response.connect(response)
    window.client.telemetry.connect(telemetry)
    window.client.start()
    app.exec()
    save_report()
    print(json.dumps(state, indent=2))
    return 0 if state["success"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
