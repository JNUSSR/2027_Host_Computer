"""Measure live telemetry while the real Qt window draws the connected MID360."""

import argparse
import json
from pathlib import Path
import statistics
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from PySide6.QtCore import QStandardPaths, QTimer
from PySide6.QtWidgets import QApplication
from main import MainWindow


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--task", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seconds", type=float, default=45)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    app = QApplication([])
    app.setApplicationName("MID360DesktopLatencyTest")
    QStandardPaths.setTestModeEnabled(True)
    window = MainWindow(connect=False)
    task = json.loads(args.task.read_text(encoding="utf-8"))
    task.update(kind="live", algorithm="fast_livo2", driver=True,
                log_directory=str(args.output))
    window.apply_session({"task": task, "yaml": task["params_yaml"]})
    window.show()
    started = time.monotonic()
    first_pose = None
    samples = []
    report = {"phase": "connect", "success": False}

    def connection(connected, _text):
        if connected and report["phase"] == "connect":
            report["phase"] = "tracking"
            window.start_task()

    def response(command, ok, data):
        if not ok:
            report["error"] = str(data)
            report["phase"] = "shutdown"
            window.close()
        elif command == "stop":
            report["phase"] = "stopped"

    def telemetry(data):
        nonlocal first_pose
        if report["phase"] == "tracking" and data.get("local_pose"):
            now = time.monotonic()
            first_pose = first_pose or now
            samples.append({"at": now, "lag_s": data["metrics"].get("sensor_lag_s"),
                            "valid": data["local_pose"]["valid"],
                            "transport_s": data.get("transport_age_s", 0)})
        elif report["phase"] == "stopped" and not data.get("task"):
            window.refresh_age()
            texts = [window.pose_age.text(),
                     *(label.text() for label in window.input_labels.values())]
            report["stopped_text"] = texts
            report["stopped_ages_hidden"] = all("s 前" not in text for text in texts)
            report["success"] = report.get("healthy", False) and report["stopped_ages_hidden"]
            window.grab().save(str(args.output / "stopped.png"))
            report["phase"] = "shutdown"
            window.close()

    def tick():
        now = time.monotonic()
        if report["phase"] == "tracking" and first_pose and now - first_pose >= args.seconds:
            recent = [sample for sample in samples if sample["at"] >= now - 10]
            lags = sorted(sample["lag_s"] for sample in recent if sample["lag_s"] is not None)
            fraction = sum(sample["valid"] for sample in recent) / max(1, len(recent))
            report.update(
                last_10s_median_lag_s=statistics.median(lags) if lags else None,
                last_10s_p95_lag_s=lags[int((len(lags) - 1) * .95)] if lags else None,
                last_10s_valid_fraction=fraction,
                max_transport_s=max(sample["transport_s"] for sample in samples),
                healthy=bool(lags and max(lags) < 1 and fraction >= .8))
            window.grab().save(str(args.output / "tracking.png"))
            report["phase"] = "stopping"
            window.request_stop()
        if now - started > 240 and report["phase"] != "shutdown":
            report["error"] = "GUI live latency test timed out"
            report["phase"] = "shutdown"
            window.close()

    timer = QTimer()
    timer.timeout.connect(tick)
    timer.start(200)
    window.client.connection.connect(connection)
    window.client.response.connect(response)
    window.client.telemetry.connect(telemetry)
    window.client.start()
    app.exec()
    report["samples"] = samples
    (args.output / "gui-latency.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({key: value for key, value in report.items() if key != "samples"},
                     ensure_ascii=False), flush=True)
    return 0 if report["success"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
