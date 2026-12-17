#!/usr/bin/env python3
"""Measure the public localizer's sensor backlog during a bounded live run."""

import argparse
from collections import Counter
from contextlib import contextmanager
import csv
import json
import os
from pathlib import Path
import signal
import statistics
import subprocess
import sys
import threading
import time


PROJECT = Path(__file__).resolve().parents[1]


@contextmanager
def desktop_telemetry(mode, environment):
    if mode == "none":
        yield
        return
    os.environ.update({key: value for key, value in environment.items()
                       if key.startswith("ROS_") or key in
                       {"RMW_IMPLEMENTATION", "CYCLONEDDS_URI"}})
    os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")
    os.environ.setdefault("CYCLONEDDS_URI", f"file://{PROJECT / 'config/cyclonedds.xml'}")
    sys.path.insert(0, str(PROJECT / "desktop_app"))
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from wsl_backend import TelemetryNode
    rclpy.init()
    node = TelemetryNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    node.configure_task({"kind": "pcd_map", "algorithm": "fast_livo2"})
    # Recreate the former desktop cloud reader for before/after comparisons.
    cloud_topic = "/mid360_live/fastlivo2/cloud_registered"
    if mode in {"all", "no-lidar"} and not any(
            subscription.topic_name == cloud_topic for subscription in node.subscriptions):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import PointCloud2
        node.odom_subscriptions.append(node.create_subscription(
            PointCloud2, cloud_topic,
            lambda message: node.receive_cloud("fast_livo2", message),
            qos_profile_sensor_data))
    removed = set()
    if mode in {"no-cloud", "status-only"}:
        removed.add("/mid360_live/fastlivo2/cloud_registered")
    if mode in {"no-lidar", "status-only"}:
        removed.add("/livox/lidar")
    for subscriptions in (node.owned_subscriptions, node.odom_subscriptions):
        for subscription in list(subscriptions):
            if subscription.topic_name in removed:
                node.destroy_subscription(subscription)
                subscriptions.remove(subscription)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        yield
    finally:
        executor.shutdown(timeout_sec=10)
        thread.join(timeout=10)
        node.destroy_node()
        rclpy.shutdown()


def read_rows(path):
    if not path.exists():
        return []
    with path.open() as stream:
        return list(csv.DictReader(stream))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seconds", type=float, default=35.0)
    parser.add_argument("--domain", type=int, default=188)
    parser.add_argument("--thread-limit", type=int)
    parser.add_argument("--no-driver", action="store_true")
    parser.add_argument("--desktop-telemetry", default="none",
                        choices=("none", "all", "no-cloud", "no-lidar", "status-only"))
    args = parser.parse_args()
    if args.seconds <= 0 or (args.thread_limit is not None and args.thread_limit < 1):
        parser.error("duration and thread limit must be positive")
    args.output.mkdir(parents=True, exist_ok=False)
    environment = dict(os.environ, ROS_DOMAIN_ID=str(args.domain))
    if args.thread_limit is not None:
        environment.update(OMP_NUM_THREADS=str(args.thread_limit),
                           OMP_THREAD_LIMIT=str(args.thread_limit))
    command = ["bash", str(PROJECT / "scripts/mid360_ros.sh"), "localize",
               "--config", str(args.config), "--log-root", str(args.output)]
    if args.no_driver:
        command.append("--no-driver")
    with desktop_telemetry(args.desktop_telemetry, environment), (
            args.output / "launcher.log").open("w") as stream:
        process = subprocess.Popen(command, env=environment, stdout=stream,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        try:
            deadline = time.monotonic() + args.seconds
            while time.monotonic() < deadline and process.poll() is None:
                time.sleep(.1)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
    directories = sorted(args.output.glob("mid360_localize_*"))
    if len(directories) != 1:
        raise RuntimeError("Expected one run directory, inspect launcher.log")
    directory = directories[0]
    local = read_rows(directory / "local_trajectory.csv")
    mapped = read_rows(directory / "map_trajectory.csv")
    matches = read_rows(directory / "matches.csv")
    states = read_rows(directory / "state_changes.csv")
    # Status output also records backlog when global search has not started.
    lags = []
    for line in (args.output / "launcher.log").read_text(errors="replace").splitlines():
        if line.startswith("数据延迟 s "):
            try:
                lags.append(float(line.split()[-1]))
            except ValueError:
                pass
    recent = lags[-10:]
    report = {
        "returncode": process.returncode,
        "thread_limit": args.thread_limit,
        "desktop_telemetry": args.desktop_telemetry,
        "seconds": args.seconds,
        "local_poses": len(local),
        "valid_map_poses": len(mapped),
        "match_reasons": dict(Counter(row["reason"] for row in matches)),
        "states": states,
        "last_10_samples_lag_median_s": statistics.median(recent) if recent else None,
        "last_10_samples_lag_max_s": max(recent) if recent else None,
        "last_sensor_lag_s": lags[-1] if lags else None,
        "sensor_span_s": ((int(local[-1]["stamp_ns"]) - int(local[0]["stamp_ns"])) / 1e9
                          if len(local) > 1 else 0),
        "receipt_span_s": (float(local[-1]["elapsed_s"]) - float(local[0]["elapsed_s"])
                           if len(local) > 1 else 0),
    }
    (args.output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    return process.returncode


if __name__ == "__main__":
    raise SystemExit(main())
