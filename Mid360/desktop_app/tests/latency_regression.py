"""Measure real-time bag replay telemetry and startup/stop responsiveness."""

import argparse
import json
from pathlib import Path
import re
import secrets
import socket
import statistics
import subprocess
import time

from integration import Connection


class MeasuredConnection(Connection):
    def __init__(self, *args):
        self.samples = []
        super().__init__(*args)

    def read(self):
        message = super().read()
        if message["type"] == "telemetry":
            data = message["data"]
            self.samples.append({
                "at": time.monotonic(),
                "transport_s": max(0, time.time() - data["updated_unix"]),
                "state": data["state"], "active": bool(data["task"]),
                "pose_age_s": (data.get("local_pose") or {}).get("age_s"),
                "pose_valid": (data.get("local_pose") or {}).get("valid", False),
                "sensor_lag_s": data.get("metrics", {}).get("sensor_lag_s"),
                "inputs": data["inputs"],
            })
        return message


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--task", type=Path, required=True)
    parser.add_argument("--bag", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seconds", type=float, default=30)
    parser.add_argument("--cycles", type=int, default=2)
    parser.add_argument("--rate", type=float, default=1.0)
    parser.add_argument("--live", action="store_true")
    parser.add_argument("--runtime-log-directory")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    token = secrets.token_urlsafe(32)
    script = "/mnt/f/Visual_Studying/2027_Host_Computer/Mid360/desktop_app/start_wsl_backend.sh"
    process = subprocess.Popen(
        ["wsl.exe", "-d", "Ubuntu", "--", "env", "ROS_DOMAIN_ID=187",
         "bash", script, "--token", token],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        encoding="utf-8", errors="replace")
    client = None
    report = {"cycles": [], "success": False}
    try:
        for line in process.stdout:
            if line.startswith("READY "):
                port = json.loads(line[6:])["port"]
                client = MeasuredConnection(
                    socket.create_connection(("127.0.0.1", port), timeout=90), token)
                break
        if client is None:
            raise RuntimeError("Backend failed startup")
        task = json.loads(args.task.read_text(encoding="utf-8"))
        task.update(kind="replay", pipeline="odometry", driver=False,
                    bag_path=args.bag, playback_rate=args.rate, log_directory=str(args.output))
        if args.live:
            task.update(kind="live", driver=True)
        if args.runtime_log_directory:
            task["log_directory"] = args.runtime_log_directory
        for cycle in range(args.cycles):
            client.samples.clear()
            start = time.monotonic()
            result = client.request("start", task)
            startup_s = time.monotonic() - start
            if not args.live:
                client.request("playback", {"action": "resume"})
            client.observe(args.seconds)
            stop = time.monotonic()
            client.request("stop")
            stop_s = time.monotonic() - stop
            client.observe(1)
            samples = list(client.samples)
            active = [s for s in samples if s["active"]]
            running = [s for s in active if s["state"] != "STOPPING"]
            recent = [s for s in running if s["at"] >= running[-1]["at"] - 10] if running else []
            lags = sorted(s["sensor_lag_s"] for s in recent if s["sensor_lag_s"] is not None)
            valid_fraction = (sum(s["pose_valid"] for s in recent) / len(recent)) if recent else 0
            item = {
                "cycle": cycle, "startup_s": startup_s, "stop_s": stop_s,
                "max_snapshot_gap_s": max((b["at"] - a["at"]
                    for a, b in zip(samples, samples[1:])), default=0),
                "max_transport_s": max((s["transport_s"] for s in samples), default=0),
                "final_running_sample": running[-1] if running else None,
                "last_10s_median_sensor_lag_s": statistics.median(lags) if lags else None,
                "last_10s_p95_sensor_lag_s": lags[int((len(lags) - 1) * .95)] if lags else None,
                "last_10s_pose_valid_fraction": valid_fraction,
                "healthy": bool(lags and max(lags) < 1 and valid_fraction >= .8),
                "samples": samples, "result": result,
            }
            report["cycles"].append(item)
            print(json.dumps({k: v for k, v in item.items() if k != "samples"},
                             ensure_ascii=False), flush=True)
        valid = [s for c in report["cycles"] for s in c["samples"] if s["pose_valid"]]
        if not valid:
            raise AssertionError("No tracking samples")
        report["success"] = all(c["healthy"] for c in report["cycles"])
    finally:
        if client:
            try:
                client.request("shutdown")
            finally:
                client.close()
        process.wait(timeout=90)
        report["service_exit_code"] = process.returncode
        for path in args.output.glob("mid360_live_*/fast_livo2.log"):
            text = path.read_text(encoding="utf-8", errors="replace")
            values = [abs(float(value)) for value in re.findall(
                r"IMU and LiDAR not synced! delta time: (-?\d+\.\d+)", text)]
            report.setdefault("algorithm_logs", []).append({
                "path": str(path), "bytes": path.stat().st_size,
                "max_imu_lidar_difference_s": max(values) if values else None,
                "last_imu_lidar_difference_s": values[-1] if values else None,
            })
        (args.output / "latency-regression.json").write_text(
            json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    return 0 if report["success"] and process.returncode == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
