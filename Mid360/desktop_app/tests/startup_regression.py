"""Replay a failed desktop task configuration through the real WSL service."""

import argparse
import json
from pathlib import Path
import secrets
import subprocess
import sys
import time

from integration import Connection


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--task", required=True, type=Path)
    parser.add_argument("--bag", required=True)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    token = secrets.token_urlsafe(32)
    script = "/mnt/f/Visual_Studying/2027_Host_Computer/Mid360/desktop_app/start_wsl_backend.sh"
    process = subprocess.Popen(
        ["wsl.exe", "-d", "Ubuntu", "--", "env", "ROS_DOMAIN_ID=187",
         "bash", script, "--token", token], stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace")
    report = {"success": False}
    client = None
    try:
        deadline = time.monotonic() + 90
        for line in process.stdout:
            if line.startswith("READY "):
                import socket
                port = json.loads(line[6:])["port"]
                client = Connection(socket.create_connection(("127.0.0.1", port), timeout=60), token)
                break
            print(line.strip(), flush=True)
            if time.monotonic() > deadline:
                raise TimeoutError("WSL service startup timed out")
        if client is None:
            raise RuntimeError("WSL service did not start")
        task = json.loads(args.task.read_text(encoding="utf-8"))
        task.update(kind="replay", pipeline="odometry", driver=False,
                    bag_path=args.bag, playback_rate=.25, log_directory=str(args.output))
        client.request("validate", task)
        report["start"] = client.request("start", task)
        client.request("playback", {"action": "resume"})
        if not client.observe(90, lambda data: bool(data.get("local_pose", {}).get("valid"))
                              if data.get("local_pose") else False):
            raise AssertionError("No valid odometry received")
        report["pose"] = client.telemetry["local_pose"]
        report["inputs"] = client.telemetry["inputs"]
        report["stop"] = client.request("stop")
        report["success"] = True
    finally:
        if client:
            client.request("shutdown")
            client.close()
        if process.poll() is None:
            process.wait(timeout=90)
        report["service_exit_code"] = process.returncode
        (args.output / "startup-regression.json").write_text(
            json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
        print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report["success"] and process.returncode == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
