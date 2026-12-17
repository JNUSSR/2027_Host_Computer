"""Exercise the real Windows-to-WSL socket and bag pipelines without hardware."""

import argparse
import json
import os
from pathlib import Path
import queue
import secrets
import socket
import subprocess
import sys
import threading
import time

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "desktop_app"))
sys.path.insert(0, str(ROOT / "scripts"))
from algorithm_catalog import ALGORITHMS
from configuration import convert_units, dump_parameter_yaml, set_nested


class Connection:
    def __init__(self, stream, token):
        self.stream = stream
        self.file = stream.makefile("rwb")
        self.sequence = 0
        self.telemetry = {}
        self.events = []
        self.send({"type": "authenticate", "token": token})
        assert self.read()["type"] == "authenticated"

    def send(self, value):
        self.file.write((json.dumps(value) + "\n").encode())
        self.file.flush()

    def read(self):
        raw = self.file.readline()
        if not raw:
            raise RuntimeError("Service disconnected")
        message = json.loads(raw)
        if message["type"] == "telemetry":
            self.telemetry = message["data"]
            self.events.extend(self.telemetry.get("events", []))
        return message

    def request(self, command, payload=None):
        self.sequence += 1
        request_id = str(self.sequence)
        self.send({"id": request_id, "command": command, "payload": payload or {}})
        heartbeat = time.monotonic()
        while True:
            message = self.read()
            if time.monotonic() - heartbeat > 1:
                self.send({"type": "heartbeat"})
                heartbeat = time.monotonic()
            if message["type"] == "response" and message["id"] == request_id:
                if not message["ok"]:
                    raise RuntimeError(message["error"])
                return message.get("data")

    def observe(self, seconds, predicate=None):
        deadline = time.monotonic() + seconds
        next_report = time.monotonic() + 5
        next_heartbeat = 0.0
        maximum = 0
        while time.monotonic() < deadline:
            if time.monotonic() >= next_heartbeat:
                self.send({"type": "heartbeat"})
                next_heartbeat = time.monotonic() + 1
            self.read()
            if time.monotonic() > next_report:
                print("OBSERVE", self.telemetry.get("state"), self.telemetry.get("inputs"),
                      bool(self.telemetry.get("local_pose")), flush=True)
                next_report = time.monotonic() + 5
            if self.telemetry.get("state") == "ERROR":
                raise RuntimeError(str(self.telemetry.get("events")))
            if self.telemetry.get("local_pose"):
                maximum += 1
            if predicate and predicate(self.telemetry):
                return True
        return maximum if predicate is None else False

    def close(self):
        self.file.close()
        self.stream.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--bag", required=True)
    parser.add_argument("--map", required=True)
    parser.add_argument("--fixed-map", required=True)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    token = secrets.token_urlsafe(32)
    script = "/mnt/f/Visual_Studying/2027_Host_Computer/Mid360/desktop_app/start_wsl_backend.sh"
    process = subprocess.Popen(["wsl.exe", "-d", "Ubuntu", "--", "env", "ROS_DOMAIN_ID=184",
        "bash", script, "--token", token], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, encoding="utf-8", errors="replace")
    lines = queue.Queue()
    def read_output():
        for line in process.stdout:
            lines.put(line)
    threading.Thread(target=read_output, daemon=True).start()
    client = None
    report = {}
    try:
        deadline = time.monotonic() + 90
        port = None
        while time.monotonic() < deadline:
            try:
                line = lines.get(timeout=1)
                print(line.strip(), flush=True)
                if line.startswith("READY "):
                    port = json.loads(line[6:])["port"]
                    break
            except queue.Empty:
                if process.poll() is not None:
                    raise RuntimeError("Backend failed startup")
        if not port:
            raise RuntimeError("Backend startup timed out")
        client = Connection(socket.create_connection(("127.0.0.1", port), timeout=60), token)
        report["catalog"] = client.request("catalog")
        preview = client.request("map_preview", {"path": args.map})
        report["preview_points"] = preview["point_count"]
        print("PREVIEW", preview["point_count"], flush=True)
        for name, pipeline, algorithm in [
            ("fast_lio", "odometry", "fast_lio"), ("fast_livo2", "odometry", "fast_livo2"),
            ("fixed_map", "fixed_map", "fast_livo2_manual_map"), ("pcd_map", "pcd_map", "fast_livo2"),
            ("fast_lio_weighted", "odometry", "fast_lio_weighted"),
            ("manual_weighted", "fixed_map", "fast_livo2_manual_weighted")]:
            config = {"/**": {"ros__parameters": {"map_pcd": args.map,
                "initial_pose": {"x_cm": 0., "y_cm": 0., "z_cm": 0., "yaw_deg": 0.}}}}
            payload = {"kind": "replay", "pipeline": pipeline, "algorithm": algorithm,
                "driver": False, "bag_path": args.bag, "fixed_map": args.fixed_map,
                "log_directory": str(args.output), "playback_rate": .5,
                "config_yaml": yaml.safe_dump(config)}
            item = ALGORITHMS[algorithm]
            native = yaml.safe_load((item.source / "config" / item.config).read_text(encoding="utf-8"))
            display = convert_units(native, item.family, True)
            if name == "manual_weighted":
                set_nested(display, "manual_weight.trusted_pcd", args.map)
                set_nested(display, "manual_weight.radius", 10.0)
                set_nested(display, "manual_weight.unknown", .3)
                set_nested(display, "manual_weight.trusted", 1.0)
            payload["params_yaml"] = dump_parameter_yaml(display)
            client.request("validate", payload)
            client.request("start", payload)
            client.observe(3)
            self_status = client.request("playback", {"action": "status"})
            assert self_status["paused"], self_status
            client.request("playback", {"action": "resume"})
            received = client.observe(75, lambda data: bool(data.get("local_pose")) and
                data.get("local_pose", {}).get("valid") and data.get("inputs", {}).get("imu", {}).get("count", 0) > 1000 and
                (bool(data.get("map_pose", {}).get("valid")) if pipeline == "pcd_map" and data.get("map_pose") else
                 bool(data.get("cloud")) if pipeline != "pcd_map" else False))
            if not received:
                raise AssertionError(f"{name} produced no usable local telemetry")
            client.request("playback", {"action": "pause"})
            paused = client.request("playback", {"action": "status"})
            assert paused["paused"]
            client.request("playback", {"action": "rate", "rate": 1.25})
            rate = client.request("playback", {"action": "status"})
            assert abs(rate["rate"] - 1.25) < .001
            client.request("playback", {"action": "resume"})
            client.observe(2)
            report[name] = client.telemetry
            client.request("stop")
            client.observe(1)
            assert client.telemetry["task"] is None
            print("PASS", name, flush=True)
        # Closing the socket must stop the owned task, and reconnect must work.
        client.request("start", {"kind": "live", "algorithm": "fast_livo2",
                                 "driver": False, "log_directory": str(args.output)})
        client.close()
        client = None
        time.sleep(12)
        client = Connection(socket.create_connection(("127.0.0.1", port), timeout=60), token)
        client.observe(1)
        assert client.telemetry["task"] is None
        report["disconnect_cleanup"] = True
        client.request("shutdown")
        client.close()
        client = None
        assert process.wait(timeout=30) == 0
        report["success"] = True
    finally:
        if client:
            report["last_snapshot"] = client.telemetry
            try:
                client.request("shutdown")
            finally:
                client.close()
        if process.poll() is None:
            process.wait(timeout=60)
        (args.output / "integration-report.json").write_text(
            json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
