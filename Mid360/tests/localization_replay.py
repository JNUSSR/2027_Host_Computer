#!/usr/bin/env python3
"""Replay a bounded real bag through LIVO2 and the independent PCD localizer."""

import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
import time

import rclpy
import yaml
from replay_regression import difference, run_case, stop_process, workspace_environment


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, required=True)
    parser.add_argument("--bag", type=Path, required=True)
    parser.add_argument("--map", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--baseline", type=Path)
    parser.add_argument("--duration", type=float, default=20)
    parser.add_argument("--rate", type=float, default=.5)
    parser.add_argument("--x-cm", type=float, default=0.0)
    parser.add_argument("--y-cm", type=float, default=0.0)
    parser.add_argument("--z-cm", type=float, default=0.0)
    parser.add_argument("--yaw", type=float, default=0.0)
    parser.add_argument("--global", dest="global_mode", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    environment = workspace_environment(args.workspace)
    environment.update(ROS_DOMAIN_ID="182", LIVO_SENSOR_CLOUD_TIME="1",
                       ROS_LOCALHOST_ONLY="1", RMW_IMPLEMENTATION="rmw_cyclonedds_cpp",
                       CYCLONEDDS_URI="file://" + str(
                           Path(__file__).resolve().parents[1] / "config/cyclonedds.xml"))
    for key in ("LIVO_FIXED_MAP_INPUT", "LIVO_FIXED_MAP_OUTPUT", "LIVO_OBSERVATIONS_OUTPUT"):
        environment.pop(key, None)
    os.environ.update(environment)
    config = args.output / "config.yaml"
    parameters = {
        "map_pcd": str(args.map), "log_directory": str(args.output),
        "odom_topic": "/regression/odom", "cloud_topic": "/regression/cloud",
        "imu_topic": "/regression/imu",
        "initial_pose.x_cm": args.x_cm, "initial_pose.y_cm": args.y_cm,
        "initial_pose.z_cm": args.z_cm, "initial_pose.yaw_deg": args.yaw,
    }
    if args.global_mode:
        parameters["initialization_mode"] = "global"
    config.write_text(yaml.safe_dump({"/**": {"ros__parameters": parameters}}))
    log_path = args.output / "localizer.log"
    log = log_path.open("w")
    process = subprocess.Popen(
        [str(args.workspace / "install/fast_livo2_map_localizer/lib/fast_livo2_map_localizer/map_localizer"),
         "--ros-args", "--params-file", str(config)],
        env=environment, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    try:
        deadline = time.monotonic() + 120
        while "LOCALIZER_READY" not in log_path.read_text():
            if process.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("Map localizer failed startup, inspect localizer.log")
            time.sleep(.2)
        args.livo_extra_args = ["-r", "/cloud_registered:=/regression/cloud"]
        record = run_case(args, "fast_livo2", "local_odometry", False, environment)
    finally:
        stop_process(process)
        log.close()
        rclpy.shutdown()
    def rows(name):
        with (args.output / name).open() as file:
            return list(csv.DictReader(file))
    matches = rows("matches.csv")
    trajectory = rows("map_trajectory.csv")
    states = rows("state_changes.csv")
    report = {
        "map": str(args.map), "duration_s": args.duration, "rate": args.rate,
        "local_poses": len(record["poses"]), "valid_map_poses": len(trajectory),
        "playback_wall_s": record["playback_wall_s"],
        "playback_max_lateness_s": record["playback_max_lateness_s"],
        "attempts": len(matches), "accepted": sum(row["accepted"] == "1" for row in matches),
        "reasons": {reason: sum(row["reason"] == reason for row in matches)
                    for reason in sorted({row["reason"] for row in matches})},
        "max_processing_ms": max((float(row["processing_ms"]) for row in matches), default=0),
        "states": states,
        "same_bag_as_map": True,
        "initialization_mode": "global" if args.global_mode else "manual",
    }
    if args.global_mode:
        searches = rows("searches.csv")
        report["search_rounds"] = len({row["round"] for row in searches})
        report["search_reasons"] = sorted({row["reason"] for row in searches})
        report["search_processing_ms"] = [float(row["processing_ms"]) for row in searches
                                           if row["candidate"] in ("-1", "0")]
        report["global_candidate_found"] = any(row["good"] == "1" for row in searches)
    if args.baseline:
        report["baseline_difference"] = difference(json.loads(args.baseline.read_text()), record)
    (args.output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
