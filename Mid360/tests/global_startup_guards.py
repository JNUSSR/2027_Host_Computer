#!/usr/bin/env python3
"""Check motion cancellation, stale input and shutdown during global search."""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
import yaml

from replay_regression import stop_process, workspace_environment


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    points = []
    for i in range(48):
        for j in range(40):
            a, b = -2.4 + i*.1, -2 + j*.1
            points += [(a, b, -1), (2.5, a, b+1), (a, 2, b+1)]
    map_path = args.output / "map.pcd"
    map_path.write_text(
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA ascii\n"
        + "".join(f"{x} {y} {z}\n" for x, y, z in points))
    parameters = {
        "map_pcd": str(map_path), "initialization_mode": "global",
        "log_directory": str(args.output),
        "odom_topic": "/guards/odom", "cloud_topic": "/guards/cloud",
        "imu_topic": "/guards/imu",
        "global_search.max_iterations": 5000000,
        "global_search.budget_s": 20.0,
    }
    config = args.output / "config.yaml"
    config.write_text(yaml.safe_dump({"/**": {"ros__parameters": parameters}}))
    environment = workspace_environment(args.workspace)
    environment.update(
        ROS_DOMAIN_ID="184", ROS_LOCALHOST_ONLY="1",
        RMW_IMPLEMENTATION="rmw_cyclonedds_cpp",
        CYCLONEDDS_URI="file://" + str(
            Path(__file__).resolve().parents[1] / "config/cyclonedds.xml"))
    os.environ.update(environment)
    log = (args.output / "node.log").open("w")
    process = subprocess.Popen(
        [str(args.workspace / "install/fast_livo2_map_localizer/lib/fast_livo2_map_localizer/map_localizer"),
         "--ros-args", "--params-file", str(config)],
        env=environment, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    node = rclpy.create_node("global_startup_guards")
    states, poses = [], []
    node.create_subscription(
        DiagnosticArray, "/mid360_localization/status",
        lambda message: states.append({v.key: v.value for v in message.status[0].values}),
        QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(PoseStamped, "/mid360_localization/map_pose", poses.append, 100)
    odom_pub = node.create_publisher(Odometry, "/guards/odom", 10)
    cloud_pub = node.create_publisher(PointCloud2, "/guards/cloud", 10)
    stamp = 1_000_000_000

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if process.poll() is not None:
                raise AssertionError("Node exited unexpectedly, inspect node.log")
            rclpy.spin_once(node, timeout_sec=.01)

    def send(x=0):
        nonlocal stamp
        stamp += 100_000_000
        header = Header(frame_id="odom")
        header.stamp.sec, header.stamp.nanosec = divmod(stamp, 10**9)
        odom = Odometry(header=header, child_frame_id="body")
        odom.pose.pose.position.x = float(x)
        odom.pose.pose.orientation.w = 1.0
        odom_pub.publish(odom)
        cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, points))
        spin(.1)

    def wait_running(round_number, x=0):
        deadline = time.monotonic() + 15
        while not states or int(states[-1].get("search_round", 0)) < round_number or \
                states[-1]["reason"] != "global_search_running":
            send(x)
            assert time.monotonic() < deadline, f"Search did not start: {states[-1:]}"

    try:
        deadline = time.monotonic() + 30
        while not states or not odom_pub.get_subscription_count() or \
                not cloud_pub.get_subscription_count():
            spin(.05)
            assert time.monotonic() < deadline, "Node did not become ready"
        wait_running(1)
        for _ in range(6):
            send(.3)
        assert any(s["reason"] == "search_robot_moved" for s in states), \
            "Movement did not cancel the search"
        assert not poses, "Motion cancellation published a map pose"
        wait_running(2, .3)
        spin(1.6)
        assert any(s["reason"] == "odometry_stale" for s in states), \
            "Stale input did not cancel the search"
        assert not poses, "Stale search published a map pose"
        wait_running(3, .3)
        started = time.monotonic()
        os.killpg(process.pid, signal.SIGINT)
        assert process.wait(timeout=5) == 0, "Search did not exit cleanly"
        shutdown_s = time.monotonic() - started
        report = {
            "passed": True, "motion_cancelled": True, "stale_input_cancelled": True,
            "map_poses": len(poses), "shutdown_s": shutdown_s,
        }
    finally:
        stop_process(process)
        log.close()
        node.destroy_node()
        rclpy.shutdown()
    (args.output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
