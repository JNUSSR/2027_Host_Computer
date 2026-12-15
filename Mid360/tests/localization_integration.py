#!/usr/bin/env python3
"""Exercise ROS pairing, loss, recovery and reset handling without hardware."""

import argparse
import csv
import copy
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from rclpy.qos import DurabilityPolicy, QoSProfile
import yaml

from replay_regression import stop_process, workspace_environment


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    environment = workspace_environment(args.workspace)
    environment.update(ROS_DOMAIN_ID="181", ROS_LOCALHOST_ONLY="1",
                       RMW_IMPLEMENTATION="rmw_cyclonedds_cpp",
                       CYCLONEDDS_URI="file://" + str(
                           Path(__file__).resolve().parents[1] / "config/cyclonedds.xml"))
    os.environ.update(environment)
    points = []
    for i in range(48):
        for j in range(40):
            a, b = -2.4 + i*.1, -2 + j*.1
            points += [(a, b, -1), (2.5, a, b+1), (a, 2, b+1)]
    map_path = args.output / "room.pcd"
    map_path.write_text(
        "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
        f"COUNT 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA ascii\n"
        + "".join(f"{x} {y} {z}\n" for x, y, z in points))
    config = args.output / "config.yaml"
    config.write_text(yaml.safe_dump({"/**": {"ros__parameters": {
        "map_pcd": str(map_path), "log_directory": str(args.output),
        "odom_topic": "/integration/odom", "cloud_topic": "/integration/cloud",
        "imu_topic": "/integration/imu",
    }}}))
    log = (args.output / "node.log").open("w")
    process = subprocess.Popen(
        [str(args.workspace / "install/fast_livo2_map_localizer/lib/fast_livo2_map_localizer/map_localizer"),
         "--ros-args", "--params-file", str(config)],
        env=environment, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    node = rclpy.create_node("localizer_integration")
    states, poses = [], []
    node.create_subscription(DiagnosticArray, "/mid360_localization/status",
        lambda m: states.append((time.monotonic(), {
            v.key: v.value for v in m.status[0].values})),
        QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(PoseStamped, "/mid360_localization/map_pose",
                             lambda m: poses.append(m), 100)
    odom_pub = node.create_publisher(Odometry, "/integration/odom", 10)
    cloud_pub = node.create_publisher(PointCloud2, "/integration/cloud", 10)
    imu_pub = node.create_publisher(Imu, "/integration/imu", 10)
    stamp = 1000000000

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError("Localizer exited, inspect node.log")
            rclpy.spin_once(node, timeout_sec=.01)

    def send(cloud=True, offset=0, frame="camera_init", backwards=False, cloud_first=False,
             stamp_offset=0, imu_lag=None):
        nonlocal stamp
        stamp += -100000000 if backwards else 100000000
        header = Header(frame_id=frame)
        header.stamp.sec, header.stamp.nanosec = divmod(stamp, 10**9)
        message = Odometry(header=header, child_frame_id="body")
        message.pose.pose.orientation.w = 1.0
        point_message = None
        if cloud:
            point_message = point_cloud2.create_cloud_xyz32(
                copy.deepcopy(header), [(x+offset, y, z) for x, y, z in points])
            cloud_stamp = stamp + stamp_offset
            point_message.header.stamp.sec, point_message.header.stamp.nanosec = divmod(
                cloud_stamp, 10**9)
        if cloud_first and point_message is not None:
            cloud_pub.publish(point_message)
            spin(.03)
        odom_pub.publish(message)
        if point_message is not None and not cloud_first:
            cloud_pub.publish(point_message)
        if imu_lag is not None:
            imu = Imu()
            imu.header.stamp.sec, imu.header.stamp.nanosec = divmod(
                stamp + int(imu_lag * 10**9), 10**9)
            imu_pub.publish(imu)
        spin(.1)

    def current():
        return states[-1][1]["state"] if states else None

    try:
        deadline = time.monotonic() + 30
        while not states or not odom_pub.get_subscription_count() or not cloud_pub.get_subscription_count():
            spin(.1)
            if time.monotonic() > deadline:
                raise AssertionError(f"Node did not connect: status={len(states)} "
                    f"odom={odom_pub.get_subscription_count()} "
                    f"cloud={cloud_pub.get_subscription_count()} "
                    f"graph={node.get_topic_names_and_types()}")
        repeated_header = Header(frame_id="camera_init")
        repeated_header.stamp.sec = 1
        repeated_odom = Odometry(header=repeated_header, child_frame_id="body")
        repeated_odom.pose.pose.orientation.w = 1.0
        odom_pub.publish(repeated_odom)
        spin(.1)
        repeated_cloud = point_cloud2.create_cloud_xyz32(repeated_header, points)
        for _ in range(22):
            cloud_pub.publish(repeated_cloud)
            spin(.1)
        assert current() == "INITIALIZING" and not poses, \
            "Repeated copies of one cloud must not initialize"
        for _ in range(30):
            send(cloud_first=True)
        assert current() == "TRACKING" and poses, f"Valid room did not initialize: {states[-1]}"
        assert all(abs(p.pose.position.x) < .02 for p in poses), "Unexpected map correction"
        for _ in range(18):
            send(cloud=False)
        assert current() == "LOST", "Missing clouds did not invalidate map pose"
        before = len(poses)
        for _ in range(5):
            send(cloud=False)
        assert len(poses) == before, "Map poses continued after loss"
        for _ in range(30):
            send()
        assert current() == "TRACKING" and len(poses) > before, "Recovery failed"
        for _ in range(12):
            send(offset=5)
        assert current() == "LOST", "Wrong cloud did not invalidate pose"
        wrong_before = len(poses)
        for _ in range(5):
            send(offset=5)
        assert len(poses) == wrong_before, "Wrong match emitted map poses"
        for _ in range(30):
            send()
        assert current() == "TRACKING", "Second recovery failed"
        for _ in range(18):
            send(stamp_offset=1)
        assert current() == "LOST", "Mismatched sensor timestamps must invalidate output"
        before = len(poses)
        for _ in range(5):
            send(stamp_offset=1)
        assert len(poses) == before, "Unpaired clouds published map poses"
        for _ in range(30):
            send()
        assert current() == "TRACKING", "Recovery after missing timestamp pairs failed"
        for _ in range(18):
            send(imu_lag=3.0)
        assert current() == "LOST", "Upstream backlog must invalidate map pose"
        before = len(poses)
        for _ in range(5):
            send(imu_lag=3.0)
        assert len(poses) == before, "Backlogged input still published map poses"
        for _ in range(30):
            send(imu_lag=0.0)
        assert current() == "TRACKING", "Recovery after backlog failed"
        send(backwards=True)
        spin(.3)
        assert current() == "ERROR", "Odometry timestamp reset must require restart"
        before = len(poses)
        for _ in range(5):
            send()
        assert len(poses) == before, "Reset estimator still published map poses"
        report = {"passed": True, "map_poses": len(poses),
                  "states": sorted({s["state"] for _, s in states})}
    finally:
        stop_process(process)
        log.close()
        node.destroy_node()
        rclpy.shutdown()
    with (args.output / "matches.csv").open() as file:
        rows = list(csv.DictReader(file))
    report["matches"] = len(rows)
    report["reasons"] = sorted({row["reason"] for row in rows})
    (args.output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
