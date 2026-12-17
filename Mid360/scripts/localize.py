#!/usr/bin/env python3
"""Launch ordinary LIVO2 with a separate, guarded PCD map localizer."""

import argparse
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
import yaml

from algorithm_catalog import PROJECT
from check_workspace import check_packages
from live_coordinates import CoordinateState, Processes, mapper_command, yaw_degrees


TEMPLATE = PROJECT / "algorithms/fast_livo2_map_localizer/config/localization.yaml"


def config_yaml(document):
    class ConfigDumper(yaml.SafeDumper):
        pass

    def represent_float(dumper, value):
        text = f"{value:.2f}" if value == round(value, 2) else repr(value)
        return dumper.represent_scalar("tag:yaml.org,2002:float", text)

    ConfigDumper.add_representer(float, represent_float)
    return yaml.dump(document, Dumper=ConfigDumper, sort_keys=False, allow_unicode=True)


def flatten(values, prefix=""):
    result = {}
    for key, value in values.items():
        if not isinstance(key, str):
            raise ValueError("配置项名称必须为字符串")
        name = f"{prefix}.{key}" if prefix else key
        if isinstance(value, dict):
            nested = flatten(value, name)
            if result.keys() & nested.keys():
                raise ValueError(f"重复配置项 {name}")
            result.update(nested)
        else:
            if name in result:
                raise ValueError(f"重复配置项 {name}")
            result[name] = value
    return result


def load_config(path):
    path = path.expanduser().resolve(strict=True)
    with path.open(encoding="utf-8") as file:
        document = yaml.safe_load(file)
    try:
        parameters = document["/**"]["ros__parameters"]
        if not isinstance(parameters, dict):
            raise TypeError
    except (TypeError, KeyError):
        raise ValueError("配置需要 /** -> ros__parameters 结构") from None
    with TEMPLATE.open(encoding="utf-8") as file:
        defaults = flatten(yaml.safe_load(file)["/**"]["ros__parameters"])
    requested = flatten(parameters)
    mode = requested.get("initialization_mode", "manual")
    if mode not in ("manual", "global"):
        raise ValueError("initialization_mode 必须为 manual 或 global")
    legacy = {"initial_pose.x", "initial_pose.y", "initial_pose.z",
              "fine_leaf", "coarse_leaf", "min_range", "max_range",
              "coarse_distance", "fine_distance", "inlier_distance", "max_rmse",
              "initial_translation", "tracking_translation", "consistency_translation"}
    if requested.keys() & legacy:
        raise ValueError("旧配置使用米，请将位置和距离数值乘以 100，并给参数名加上 _cm")
    if mode == "manual" and not all(name in requested for name in
               ("initial_pose.x_cm", "initial_pose.y_cm", "initial_pose.z_cm",
                "initial_pose.yaw_deg")):
        raise ValueError("请显式填写 initial_pose 的 x_cm、y_cm、z_cm 和 yaw_deg")
    unknown = requested.keys() - defaults.keys()
    if unknown:
        raise ValueError(f"未知配置项 {', '.join(sorted(unknown))}")
    values = dict(defaults, **requested)
    if not isinstance(values["map_pcd"], str) or not values["map_pcd"].strip():
        raise ValueError("请在配置的 map_pcd 填写地图 PCD 路径")
    map_path = Path(values["map_pcd"]).expanduser()
    if not map_path.is_absolute():
        map_path = path.parent / map_path
    map_path = map_path.resolve(strict=True)
    if not map_path.is_file() or map_path.suffix.lower() != ".pcd":
        raise ValueError("map_pcd 必须指向已有的 .pcd 文件")
    for name, default in defaults.items():
        if name in ("map_pcd", "initialization_mode"):
            continue
        value = values[name]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f"{name} 必须是有限数值")
        if isinstance(default, int) and not isinstance(value, int):
            raise ValueError(f"{name} 必须是整数")
        if isinstance(default, float):
            values[name] = float(value)
        if name.startswith("initial_pose.") or name in (
                "global_search.min_z_cm", "global_search.max_z_cm"):
            continue
        if value < 0 or (value == 0 and name not in
                         ("min_range_cm", "global_search.seed", "global_search.score_margin")):
            raise ValueError(f"{name} 超出范围")
    if (values["max_range_cm"] <= values["min_range_cm"]
            or values["fine_leaf_cm"] > values["coarse_leaf_cm"]
            or values["fine_distance_cm"] > values["coarse_distance_cm"]
            or values["min_inlier_ratio"] > 1 or values["min_geometry_ratio"] > 1
            or values["min_inliers"] < 20 or values["rate"] > 20
            or any(values[key] > 180 for key in
                   ("initial_rotation_deg", "tracking_rotation_deg", "max_tilt_deg"))):
        raise ValueError("配准阈值存在不一致或超出范围的设置")
    if (values["global_search.min_z_cm"] > values["global_search.max_z_cm"]
            or values["global_search.normal_radius_cm"] <= values["global_search.leaf_cm"]
            or values["global_search.feature_radius_cm"] <= values["global_search.normal_radius_cm"]
            or values["global_search.score_margin"] > 1
            or values["global_search.motion_rotation_deg"] > 180
            or values["global_search.batch_iterations"] > values["global_search.max_iterations"]):
        raise ValueError("全局搜索阈值存在不一致或超出范围的设置")
    values["map_pcd"] = str(map_path)
    return values


class LocalizationDisplay(Node):
    def __init__(self, timeout):
        super().__init__("mid360_localization_display")
        self.local = CoordinateState()
        self.status = {}
        self.status_at = 0.0
        self.map_pose = None
        self.pose_at = 0.0
        self.timeout = timeout
        self.owned = [
            self.create_subscription(Odometry, "/mid360_live/fastlivo2/odom",
                                     self.receive_local, qos_profile_sensor_data),
            self.create_subscription(PoseStamped, "/mid360_localization/map_pose",
                                     self.receive_pose, 10),
            self.create_subscription(DiagnosticArray, "/mid360_localization/status",
                                     self.receive_status, QoSProfile(
                                         depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        ]

    def receive_local(self, message):
        self.local.update(message, time.monotonic())

    def receive_pose(self, message):
        p = message.pose.position
        if (message.header.frame_id != "map"
                or not all(math.isfinite(x) for x in (p.x, p.y, p.z))
                or yaw_degrees(message.pose.orientation) is None):
            self.map_pose = None
            return
        self.map_pose = message
        self.pose_at = time.monotonic()

    def receive_status(self, message):
        for item in message.status:
            if item.name != "mid360_map_localization":
                continue
            self.status = {pair.key: pair.value for pair in item.values}
            self.status_at = time.monotonic()
            if self.status.get("state") != "TRACKING":
                self.map_pose = None

    def map_valid(self, now):
        return (self.status.get("state") == "TRACKING" and self.map_pose is not None
                and now - self.status_at < self.timeout and now - self.pose_at < self.timeout)

    def lines(self, now):
        state = self.status.get("state", "INITIALIZING")
        if self.status_at and now - self.status_at >= self.timeout:
            state = "LOST"
        reason = self.status.get("reason", "waiting_for_localizer")
        lines = ["MID360 地图定位", f"状态   {state}   {reason}", ""]
        if self.map_valid(now):
            p = self.map_pose.pose.position
            yaw = yaw_degrees(self.map_pose.pose.orientation)
            lines += [f"地图绝对位置   X {p.x * 100:+.2f}   Y {p.y * 100:+.2f}"
                      f"   Z {p.z * 100:+.2f} cm",
                      f"地图偏航       {yaw:+.2f} 度"]
        else:
            lines.append("地图位置无效，等待初始化或重新匹配")
        if reason == "upstream_data_lag":
            lines.append("输入数据积压，请检查同域桌面服务、回放速度和运行负载")
        local = self.local
        if local.position_cm is not None and not local.invalid:
            x, y, z = local.position_cm
            age = now - local.updated_at
            lines += ["", f"本次启动的局部位移   X {x:+.2f}   Y {y:+.2f}   Z {z:+.2f} cm",
                      f"局部里程计最近更新   {age:.2f} s 前"]
        lines += ["", f"匹配比例   {self.status.get('inlier_ratio', '--')}",
                  f"残差 cm    {self.status.get('rmse_cm', '--')}",
                  f"几何指标   {self.status.get('geometry_ratio', '--')}",
                  f"处理 ms    {self.status.get('processing_ms', '--')}",
                  f"数据延迟 s {self.status.get('sensor_lag_s', '--')}",
                  f"确认次数   {self.status.get('confirmations', '0')}"
                  f" / {self.status.get('required_confirmations', '3')}"]
        if self.status.get("initialization_mode") == "global":
            lines += [f"搜索轮次   {self.status.get('search_round', '0')}",
                      f"搜索迭代   {self.status.get('search_iterations', '0')}",
                      f"搜索候选   {self.status.get('search_candidates', '0')}",
                      f"搜索 ms    {self.status.get('search_processing_ms', '--')}"]
        lines += ["", "Ctrl+C 退出"]
        return lines


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--no-driver", action="store_true")
    parser.add_argument("--log-root", type=Path, default=Path.home() / ".ros/log")
    args = parser.parse_args()
    try:
        parameters = load_config(args.config)
    except (OSError, ValueError, yaml.YAMLError) as error:
        parser.error(str(error))
    lock = open(f"/tmp/mid360-live-{os.getuid()}-{os.environ.get('ROS_DOMAIN_ID', '0')}.lock", "w")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print("同一 ROS domain 的实时程序已在运行，请先停止。", file=sys.stderr)
        return 2
    workspace = os.environ.get("MID360_WORKSPACE", str(PROJECT.parent / ".workspaces/mid360"))
    livox_ws = os.environ.get("MID360_LIVOX_WS", workspace)
    livo_ws = os.environ.get("MID360_LIVO_WS", workspace)
    check_packages([("fast_livo2", livo_ws), ("fast_livo2_map_localizer", workspace),
                    ("mid360_live", livox_ws)]
                   + ([] if args.no_driver else [("livox_ros_driver2", livox_ws)]))
    log_root = args.log_root.expanduser().resolve()
    log_root.mkdir(parents=True, exist_ok=True)
    directory = log_root / (
        time.strftime("mid360_localize_%Y%m%d_%H%M%S") + f"_{os.getpid()}")
    directory.mkdir(parents=True, exist_ok=False)
    parameters["log_directory"] = str(directory)
    effective = directory / "effective.yaml"
    effective.write_text(config_yaml({"/**": {"ros__parameters": parameters}}),
                         encoding="utf-8")
    shutil.copyfile(args.config, directory / "requested.yaml")
    digest = hashlib.sha256()
    with Path(parameters["map_pcd"]).open("rb") as file:
        for block in iter(lambda: file.read(1024 * 1024), b""):
            digest.update(block)
    localizer_command = ["ros2", "run", "fast_livo2_map_localizer", "map_localizer",
                         "--ros-args", "--params-file", str(effective)]
    processes = Processes(directory)
    processes.environment["LIVO_SENSOR_CLOUD_TIME"] = "1"
    # Keep registration CPU use bounded without changing the mapper's estimator settings.
    processes.environment["OPENBLAS_NUM_THREADS"] = "1"
    (directory / "run.json").write_text(json.dumps({
        "config": str(args.config.resolve()), "map_pcd": parameters["map_pcd"],
        "map_sha256": digest.hexdigest(), "map_bytes": Path(parameters["map_pcd"]).stat().st_size,
        "mapper": mapper_command("fast_livo2"), "localizer": localizer_command,
        "initialization_mode": parameters["initialization_mode"],
        "initial_pose_reference": ("automatic map-to-odometry search; initial_pose ignored"
            if parameters["initialization_mode"] == "global" else
            "IMU body at first valid odometry sensor timestamp"),
        "config_length_unit": "cm", "trajectory_position_unit": "cm",
        "ros_position_unit": "m",
        "runtime_environment": {key: processes.environment[key] for key in (
            "ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "RMW_IMPLEMENTATION",
            "CYCLONEDDS_URI", "OMP_NUM_THREADS", "OMP_THREAD_LIMIT",
            "OMP_WAIT_POLICY", "GOMP_SPINCOUNT", "OPENBLAS_NUM_THREADS")
            if key in processes.environment},
    }, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    stopping = False

    def stop_requested(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop_requested)
    signal.signal(signal.SIGTERM, stop_requested)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    display = None
    interactive = sys.stdout.isatty()
    screen_started = False
    result = 0
    failure = None
    try:
        display = LocalizationDisplay(parameters["timeout"])
        if (display.count_publishers("/mid360_live/fastlivo2/odom")
                or display.count_publishers("/mid360_localization/status")):
            raise RuntimeError("目标话题已有定位节点，请先停止该节点或使用独立 ROS_DOMAIN_ID")
        processes.start("localizer", localizer_command)
        print(f"正在检查地图，运行日志 {directory}", flush=True)
        deadline = time.monotonic() + 120
        while not stopping and display.status.get("ready") != "true":
            rclpy.spin_once(display, timeout_sec=0.1)
            processes.check()
            if time.monotonic() >= deadline:
                raise RuntimeError("地图检查超时，请查看 localizer.log")
        if not stopping:
            processes.start("converter", ["ros2", "run", "mid360_live", "livox_cloud_converter",
                "--ros-args", "-r", "/livox/lidar_pc2:=/mid360_live/lidar_pc2",
                "-r", "__node:=mid360_live_converter"])
            processes.start("fast_livo2", mapper_command("fast_livo2"))
            if not args.no_driver:
                deadline = time.monotonic() + 1.5
                while time.monotonic() < deadline and not stopping:
                    rclpy.spin_once(display, timeout_sec=0.1)
                if not stopping and not (display.count_publishers("/livox/lidar")
                                         or display.count_publishers("/livox/imu")):
                    processes.start("driver", ["ros2", "launch", "livox_ros_driver2",
                                               "msg_MID360s_launch.py"])
        if interactive:
            print("\033[?1049h\033[?25l", end="", flush=True)
            screen_started = True
        next_render = 0.0
        while not stopping and rclpy.ok():
            rclpy.spin_once(display, timeout_sec=0.05)
            now = time.monotonic()
            if now >= next_render:
                processes.check()
                print(("\033[H\033[J" if interactive else "") +
                      "\n".join(display.lines(now)), flush=True)
                next_render = now + (0.2 if interactive else 1.0)
    except Exception as error:
        result = 1
        failure = str(error)
    finally:
        processes.stop()
        if display is not None:
            display.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if screen_started:
            print("\033[?25h\033[?1049l", end="", flush=True)
        lock.close()
    if failure is not None:
        print(f"地图定位运行失败\n{failure}", file=sys.stderr)
    if display is not None and display.status:
        print(f"退出前状态 {display.status.get('state', '--')}  "
              f"{display.status.get('reason', '--')}  "
              f"数据延迟 {display.status.get('sensor_lag_s', '--')} s", flush=True)
    print(f"地图定位已停止。运行日志 {directory}", flush=True)
    return result


if __name__ == "__main__":
    sys.exit(main())
