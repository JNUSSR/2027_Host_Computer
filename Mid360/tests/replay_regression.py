#!/usr/bin/env python3
"""Compare pre-migration and current algorithms on the same bounded bag input."""

import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.serialization import deserialize_message
from rclpy.qos import QoSProfile
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
from nav_msgs.msg import Odometry

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from algorithm_catalog import ALGORITHMS, PROJECT


def workspace_environment(workspace):
    result = subprocess.run(
        ["bash", "-c", 'source "$1/install/setup.bash" >/dev/null && env -0',
         "bash", str(workspace)], capture_output=True, check=True,
    )
    environment = dict(item.split("=", 1) for item in result.stdout.decode().split("\0") if item)
    environment.update(
        OMP_NUM_THREADS="1", OMP_THREAD_LIMIT="1", OPENBLAS_NUM_THREADS="1",
        OMP_WAIT_POLICY="PASSIVE", GOMP_SPINCOUNT="0", LIVO_SENSOR_ODOM_TIME="1",
    )
    return environment


def stop_process(process):
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        if process.poll() is not None:
            return
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            return
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            continue


def run_case(args, name, label, reference, environment):
    algorithm = ALGORITHMS[name]
    workspace = args.reference_workspace if reference else args.workspace
    source = args.reference_root if reference else PROJECT
    package = ("fast_livo" if algorithm.family == "livo2" else "fast_lio") if reference else name
    directory = ("fast_livo2_ros2_src" if algorithm.family == "livo2"
                 else "fast_lio_comparison") if reference else f"algorithms/{name}"
    source = source / directory
    (source / "Log").mkdir(exist_ok=True)
    (source / "PCD").mkdir(exist_ok=True)
    command = [
        str(workspace / "install" / package / "lib" / package / algorithm.executable),
        "--ros-args", "--params-file", str(source / "config" / algorithm.config),
        "-p", "pcd_save.pcd_save_en:=false",
        "-p", "common.imu_topic:=/regression/imu",
        "-p", f"common.lid_topic:=/regression/{'lidar_pc2' if algorithm.family == 'livo2' else 'lidar'}",
        "-r", "__node:=regression_mapper",
        "-r", f"{'/aft_mapped_to_init' if algorithm.family == 'livo2' else '/Odometry'}:=/regression/odom",
    ]
    if algorithm.family == "lio":
        command += [
            "-p", "runtime_pos_log_enable:=false", "-p", "publish.path_en:=false",
            "-p", "publish.map_en:=false", "-p", "publish.scan_publish_en:=false",
            "-p", "publish.scan_bodyframe_pub_en:=false",
        ]
        if reference:
            command += ["-p", f"static_confidence.enabled:={'true' if name.endswith('weighted') else 'false'}"]
    else:
        command += ["-p", "common.img_en:=0", "-p", "evo.pose_output_en:=false",
                    "-p", "image_save.img_save_en:=false"]
        command += getattr(args, "livo_extra_args", [])

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.bag), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    types = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()
             if topic.name in ("/livox/lidar", "/livox/imu")}
    if set(types) != {"/livox/lidar", "/livox/imu"}:
        raise RuntimeError("The input bag must contain Livox CustomMsg and IMU topics")
    node = rclpy.create_node("regression_capture")
    publishers = {
        topic: node.create_publisher(message_type, topic.replace("/livox/", "/regression/"),
                                     QoSProfile(depth=256))
        for topic, message_type in types.items()
    }
    poses = []

    def receive(message):
        p, q = message.pose.pose.position, message.pose.pose.orientation
        poses.append({
            "stamp_ns": message.header.stamp.sec * 10**9 + message.header.stamp.nanosec,
            "position": [p.x, p.y, p.z], "quaternion": [q.x, q.y, q.z, q.w],
        })

    subscription = node.create_subscription(Odometry, "/regression/odom", receive,
                                             QoSProfile(depth=10000))
    processes = []
    counts = {topic: 0 for topic in types}
    log_path = args.output / f"{label}.log"
    try:
        with log_path.open("w") as log:
            processes.append(subprocess.Popen(command, env=environment, stdout=log,
                                               stderr=subprocess.STDOUT, start_new_session=True))
            if algorithm.family == "livo2":
                converter = workspace / "install/mid360_live/lib/mid360_live/livox_cloud_converter"
                processes.append(subprocess.Popen(
                    [str(converter), "--ros-args",
                     "-r", "/livox/lidar:=/regression/lidar",
                     "-r", "/livox/lidar_pc2:=/regression/lidar_pc2"],
                    env=environment, stdout=log, stderr=subprocess.STDOUT, start_new_session=True))
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
                if any(process.poll() is not None for process in processes):
                    raise RuntimeError(f"{label} exited during startup; see {log_path}")
                connected = all(pub.get_subscription_count() > 0 for pub in publishers.values())
                connected &= (algorithm.family != "livo2"
                              or node.count_subscribers("/regression/lidar_pc2") > 0)
                if connected:
                    break
            else:
                raise RuntimeError(f"{label} did not connect to input topics")
            warmup = time.monotonic() + 1
            while time.monotonic() < warmup:
                rclpy.spin_once(node, timeout_sec=0.02)
            first = None
            wall_start = time.monotonic()
            playback_span = 0.0
            max_lateness = 0.0
            while reader.has_next():
                topic, data, stamp = reader.read_next()
                if topic not in publishers:
                    continue
                if first is None:
                    first = stamp
                elapsed = (stamp - first) / 1e9
                if elapsed > args.duration:
                    break
                target = wall_start + elapsed / args.rate
                while time.monotonic() < target:
                    rclpy.spin_once(node, timeout_sec=max(
                        0.0, min(0.005, target - time.monotonic())))
                if any(process.poll() is not None for process in processes):
                    raise RuntimeError(f"{label} exited during playback; see {log_path}")
                publishers[topic].publish(deserialize_message(data, types[topic]))
                playback_span = elapsed
                max_lateness = max(max_lateness, time.monotonic() - target)
                counts[topic] += 1
                rclpy.spin_once(node, timeout_sec=0)
            playback_wall = time.monotonic() - wall_start
            deadline = time.monotonic() + 10
            previous_count, quiet_since = -1, time.monotonic()
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
                if len(poses) != previous_count:
                    previous_count, quiet_since = len(poses), time.monotonic()
                if time.monotonic() - quiet_since >= 2:
                    break
    finally:
        for process in reversed(processes):
            stop_process(process)
        node.destroy_subscription(subscription)
        node.destroy_node()
    if len(poses) < 20 or not all(math.isfinite(x) for p in poses
                                 for x in p["position"] + p["quaternion"]):
        raise RuntimeError(f"{label} produced an empty or invalid trajectory")
    if name == "fast_lio_weighted" and "Static reference ready" not in log_path.read_text():
        raise RuntimeError(f"{label} did not activate static weighting")
    record = {"algorithm": name, "reference": reference, "inputs": counts, "poses": poses,
              "playback_span_s": playback_span, "playback_wall_s": playback_wall,
              "playback_max_lateness_s": max_lateness}
    (args.output / f"{label}.json").write_text(json.dumps(record, indent=2) + "\n")
    print(f"{label}: {len(poses)} poses, input {counts}", flush=True)
    return record


def difference(left, right):
    a = {p["stamp_ns"]: p for p in left["poses"]}
    b = {p["stamp_ns"]: p for p in right["poses"]}
    common = sorted(a.keys() & b.keys())
    if not common:
        raise RuntimeError("No common sensor timestamps in trajectories")
    distances, angles = [], []
    for stamp in common:
        p, q = a[stamp], b[stamp]
        distances.append(math.dist(p["position"], q["position"]))
        qa, qb = p["quaternion"], q["quaternion"]
        norm = math.sqrt(sum(x*x for x in qa) * sum(x*x for x in qb))
        angles.append(2 * math.acos(min(1.0, abs(sum(x*y for x, y in zip(qa, qb))) / norm)))
    return {
        "timestamps_equal": a.keys() == b.keys(),
        "matched_poses": len(common),
        "max_position_m": max(distances),
        "rms_position_m": math.sqrt(sum(x*x for x in distances) / len(distances)),
        "max_rotation_rad": max(angles),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference-root", type=Path, required=True)
    parser.add_argument("--reference-workspace", type=Path, required=True)
    parser.add_argument("--workspace", type=Path, default=PROJECT.parent / ".workspaces/mid360")
    parser.add_argument("--bag", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--rate", type=float, default=0.5)
    parser.add_argument("--domain", type=int, default=176)
    parser.add_argument("--algorithms", nargs="+", choices=ALGORITHMS, default=list(ALGORITHMS))
    args = parser.parse_args()
    if args.duration <= 0 or args.rate <= 0:
        parser.error("duration and rate must be positive")
    args.output.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY="1",
                      RMW_IMPLEMENTATION="rmw_cyclonedds_cpp")
    reference_env = workspace_environment(args.reference_workspace)
    current_env = workspace_environment(args.workspace)
    report = {"bag": str(args.bag), "duration_s": args.duration, "rate": args.rate, "algorithms": {}}
    rclpy.init()
    try:
        for name in args.algorithms:
            first = run_case(args, name, f"{name}_reference_1", True, reference_env)
            repeat = run_case(args, name, f"{name}_reference_2", True, reference_env)
            current = run_case(args, name, f"{name}_current", False, current_env)
            variation = difference(first, repeat)
            change = difference(first, current)
            position_limit = max(1e-6, 2 * variation["max_position_m"])
            rotation_limit = max(1e-6, 2 * variation["max_rotation_rad"])
            passed = (first["inputs"] == repeat["inputs"] == current["inputs"]
                      and variation["timestamps_equal"] and change["timestamps_equal"]
                      and change["max_position_m"] <= position_limit
                      and change["max_rotation_rad"] <= rotation_limit)
            report["algorithms"][name] = {
                "reference_repeat": variation, "migration_difference": change,
                "position_limit_m": position_limit, "rotation_limit_rad": rotation_limit,
                "passed": passed,
            }
            (args.output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    finally:
        rclpy.shutdown()
    print(json.dumps(report, indent=2))
    return 0 if all(r["passed"] for r in report["algorithms"].values()) else 1


if __name__ == "__main__":
    sys.exit(main())
