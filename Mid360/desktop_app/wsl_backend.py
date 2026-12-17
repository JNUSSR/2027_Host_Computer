#!/usr/bin/env python3
"""Local ROS 2 service used by the Windows MID360 desktop application."""

import argparse
import asyncio
import base64
from collections import deque
from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import struct
import sys
import threading
import time
import traceback
import uuid
import numpy as np

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rosbag2_interfaces.srv import GetRate, IsPaused, Pause, Resume, SetRate
from sensor_msgs.msg import Imu, PointCloud2
import yaml


ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / "scripts"
sys.path.insert(0, str(SCRIPTS))
from algorithm_catalog import ALGORITHMS  # noqa: E402
from live_coordinates import Processes, yaw_degrees  # noqa: E402
from localize import TEMPLATE as LOCALIZER_TEMPLATE, load_config  # noqa: E402
from pcd_preview import make_preview, validate_pcd_header  # noqa: E402
from commands import bag_player_command, pipeline_command, raw_record_command  # noqa: E402
from configuration import (convert_units, get_nested, normalize_integer_parameters,
                           upgrade_mapper_yaml, validate_finite)  # noqa: E402
from record_livox_bag import recorded_counts  # noqa: E402
from paths import to_wsl_path  # noqa: E402


STORE = Path.home() / ".local/share/mid360-desktop"
PATH_KEYS = {"map_pcd", "map_file_path", "trusted_pcd", "manual_trusted_pcd"}
RATE_MIN = 0.1
RATE_MAX = 4.0
HEARTBEAT_TIMEOUT = 8.0
IDLE_TIMEOUT = 30.0


class EventLog(deque):
    def append(self, message):
        stamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        super().append(f"{stamp}  {message}")


def _wsl_path(value):
    return to_wsl_path(value)


def _convert_parameter_paths(value, key=None):
    if isinstance(value, dict):
        return {name: _convert_parameter_paths(child, name)
                for name, child in value.items()}
    if isinstance(value, list):
        return [_convert_parameter_paths(child, key) for child in value]
    if key and key.split(".")[-1] in PATH_KEYS and isinstance(value, str) and value:
        return _wsl_path(value)
    return value


def _read_config_text(text, fallback):
    if text:
        document = yaml.safe_load(text)
    else:
        document = yaml.safe_load(fallback.read_text(encoding="utf-8"))
    if not isinstance(document, dict) or not isinstance(document.get("/**"), dict):
        raise ValueError("YAML 必须使用 /** -> ros__parameters 结构")
    parameters = document["/**"].get("ros__parameters")
    if not isinstance(parameters, dict):
        raise ValueError("YAML 缺少 ros__parameters")
    validate_finite(document)
    document["/**"]["ros__parameters"] = _convert_parameter_paths(parameters)
    return document


def _write_config(text, destination, fallback, family=None):
    reference = _read_config_text("", fallback) if family and fallback else None
    if text and reference:
        text, _changes = upgrade_mapper_yaml(text, reference, family)
    document = _read_config_text(text, fallback)
    if text and family:
        document = convert_units(document, family, to_display=False)
    if reference:
        document = normalize_integer_parameters(document, reference)
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(yaml.safe_dump(document, allow_unicode=True, sort_keys=False),
                           encoding="utf-8")
    return document


def _bag_topics(path):
    metadata = Path(path) / "metadata.yaml"
    if not metadata.is_file():
        raise ValueError("bag 目录中没有 metadata.yaml")
    document = yaml.safe_load(metadata.read_text(encoding="utf-8"))
    info = document.get("rosbag2_bagfile_information", {}) if isinstance(document, dict) else {}
    topics = {item.get("topic_metadata", {}).get("name")
              for item in info.get("topics_with_message_count", [])}
    missing = {"/livox/lidar", "/livox/imu"} - topics
    if missing:
        raise ValueError("bag 缺少 MID360 定位所需话题 " + ", ".join(sorted(missing)))
    files = info.get("relative_file_paths", [])
    if not files or any(not (Path(path) / name).is_file() for name in files):
        raise ValueError("bag 元数据引用的实际数据文件缺失")
    types = {item["topic_metadata"]["name"]: item["topic_metadata"].get("type")
             for item in info.get("topics_with_message_count", [])}
    if (types["/livox/lidar"] != "livox_ros_driver2/msg/CustomMsg"
            or types["/livox/imu"] != "sensor_msgs/msg/Imu"):
        raise ValueError("bag 的点云或 IMU 消息类型与当前 MID360 驱动不兼容")
    return topics


def _pose_form(pose, defaults=None):
    source = pose or defaults or {}
    fields = ("x_cm", "y_cm", "z_cm", "yaw_deg")
    result = {}
    for field in fields:
        try:
            value = float(source.get(field, 0.0))
        except (TypeError, ValueError):
            raise ValueError(f"参考位姿 {field} 必须是数值") from None
        if not math.isfinite(value):
            raise ValueError(f"参考位姿 {field} 必须是有限数值")
        result[field] = round(value, 2)
    return result


def normalize_task(payload):
    """Validate a UI task description without launching any processes."""
    task = dict(payload)
    kind = task.get("kind")
    if kind not in {"live", "fixed_map", "pcd_map", "replay", "record"}:
        raise ValueError("未知任务类型")
    task["kind"] = kind
    task["driver"] = bool(task.get("driver", True))
    task["reference_pose"] = _pose_form(task.get("reference_pose"))

    if kind == "record":
        if not task.get("output_directory"):
            raise ValueError("请选择录制保存目录")
        directory = _wsl_path(task.get("output_directory", ""))
        name = str(task.get("bag_name", "")).strip()
        if not name or name in {".", ".."} or "/" in name or "\\" in name:
            raise ValueError("bag 名称必须是单个目录名")
        output = Path(directory) / name
        if output.exists():
            raise ValueError(f"录制路径已存在，请更换名称 {output}")
        if not Path(directory).is_dir():
            raise ValueError(f"录制目录不存在 {directory}")
        task["output_path"] = str(output)
        return task

    if kind == "replay":
        bag = Path(_wsl_path(task.get("bag_path", ""))).resolve()
        _bag_topics(bag)
        task["bag_path"] = str(bag)
        pipeline = task.get("pipeline", "odometry")
        if pipeline not in {"odometry", "fixed_map", "pcd_map"}:
            raise ValueError("bag 回放任务类型无效")
        task["pipeline"] = pipeline
        task["driver"] = False
        if pipeline == "pcd_map":
            kind = "pcd_map"
        elif pipeline == "fixed_map":
            kind = "fixed_map"
        else:
            kind = "live"
        task["pipeline_kind"] = kind

    algorithm_name = task.get("algorithm", "fast_livo2")
    if algorithm_name not in ALGORITHMS:
        raise ValueError("算法选择无效")
    task["algorithm"] = algorithm_name
    algorithm = ALGORITHMS[algorithm_name]
    if kind == "fixed_map" and algorithm_name not in {
            "fast_livo2_manual_map", "fast_livo2_manual_weighted"}:
        raise ValueError("clean.map 需要人工地图或人工权重算法")
    if kind == "pcd_map" and algorithm.family != "livo2":
        raise ValueError("PCD 地图定位目前使用 FAST-LIVO2 局部里程计")

    if kind == "fixed_map" or task.get("pipeline_kind") == "fixed_map":
        fixed_map = Path(_wsl_path(task.get("fixed_map", ""))).resolve(strict=True)
        if fixed_map.suffix.lower() != ".map" or not fixed_map.is_file():
            raise ValueError("固定地图必须是已有的 .map 文件")
        task["fixed_map"] = str(fixed_map)
        with fixed_map.open("rb") as stream:
            header = stream.read(20)
        if len(header) != 20:
            raise ValueError("固定地图文件头不完整")
        magic, voxel_size, count = struct.unpack("<IdQ", header)
        if magic != 0x4C563232 or not math.isfinite(voxel_size) or voxel_size <= 0 or not 0 < count <= 10000000:
            raise ValueError("固定地图文件格式无效")
        display_pcd = task.get("display_pcd", "")
        if display_pcd:
            display_pcd = Path(_wsl_path(display_pcd)).resolve(strict=True)
            if display_pcd.suffix.lower() != ".pcd" or not display_pcd.is_file():
                raise ValueError("显示底图必须是已有的 .pcd 文件")
            validate_pcd_header(display_pcd)
        task["display_pcd"] = str(display_pcd) if display_pcd else ""

    if kind == "pcd_map" or task.get("pipeline_kind") == "pcd_map":
        fallback = LOCALIZER_TEMPLATE
        config_path = STORE / "configs" / f"requested-{uuid.uuid4().hex}.yaml"
        document = _write_config(task.get("config_yaml", ""), config_path, fallback)
        task["config_path"] = str(config_path)
        parameters = load_config(config_path)
        task["map_pcd"] = parameters["map_pcd"]
        validate_pcd_header(task["map_pcd"])
        task["initialization_mode"] = parameters["initialization_mode"]
        task["reference_pose"] = _pose_form({
            "x_cm": parameters.get("initial_pose.x_cm", 0.0),
            "y_cm": parameters.get("initial_pose.y_cm", 0.0),
            "z_cm": parameters.get("initial_pose.z_cm", 0.0),
            "yaw_deg": parameters.get("initial_pose.yaw_deg", 0.0),
        })
        task["config_document"] = document

    if kind in {"live", "fixed_map", "replay"}:
        if task.get("params_yaml"):
            config_path = STORE / "configs" / f"mapper-{uuid.uuid4().hex}.yaml"
            document = _write_config(task["params_yaml"], config_path,
                          algorithm.source / "config" / algorithm.config,
                          algorithm.family)
            task["params_path"] = str(config_path)
        else:
            task["params_path"] = str(algorithm.source / "config" / algorithm.config)
            document = _read_config_text("", Path(task["params_path"]))
        positive = (["preprocess.filter_size_surf", "lio.voxel_size", "lio.max_iterations"]
                    if algorithm.family == "livo2" else
                    ["filter_size_surf", "filter_size_map", "cube_side_length", "max_iteration"])
        for key in positive:
            value = get_nested(document, key)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or value <= 0:
                raise ValueError(f"算法参数 {key} 必须大于 0")
        blind = get_nested(document, "preprocess.blind", 0)
        if not isinstance(blind, (int, float)) or blind < 0:
            raise ValueError("盲区距离必须大于等于 0")
        if algorithm_name == "fast_lio_weighted":
            for key in ("voxel_size", "calibration_seconds", "max_translation", "max_rotation", "min_frames"):
                if get_nested(document, "static_confidence." + key, 0) <= 0:
                    raise ValueError(f"静态可信度参数 {key} 必须大于 0")
            for key in ("unknown_weight", "min_fraction"):
                if not 0 < get_nested(document, "static_confidence." + key, 0) <= 1:
                    raise ValueError(f"静态可信度参数 {key} 必须位于 (0, 1]")
        if algorithm_name == "fast_livo2_manual_weighted":
            trusted = get_nested(document, "manual_weight.trusted_pcd", "")
            if trusted:
                trusted_path = Path(_wsl_path(trusted)).resolve(strict=True)
                if trusted_path.suffix.lower() != ".pcd" or not trusted_path.is_file():
                    raise ValueError("可信点云必须是 .pcd 文件")
                task["trusted_pcd"] = str(trusted_path)
                validate_pcd_header(trusted_path)
                if (get_nested(document, "manual_weight.radius", 0) <= 0 or not
                    0 < get_nested(document, "manual_weight.unknown", 0) <=
                        get_nested(document, "manual_weight.trusted", 0) <= 1):
                    raise ValueError("可信半径必须大于 0，权重需要满足 0 < 其它权重 <= 可信权重 <= 1")
        if kind == "fixed_map" and get_nested(document, "lio.voxel_size") != voxel_size:
            raise ValueError(f"固定地图的体素大小为 {voxel_size * 100:.2f} cm，需要与算法 lio.voxel_size 一致")

    if task["kind"] == "replay":
        rate = float(task.get("playback_rate", 1.0))
        if not math.isfinite(rate) or not RATE_MIN <= rate <= RATE_MAX:
            raise ValueError(f"回放速度范围为 {RATE_MIN:.1f} 至 {RATE_MAX:.1f} 倍")
        task["playback_rate"] = rate
    return task


class TelemetryNode(Node):
    def __init__(self):
        super().__init__("mid360_desktop_telemetry")
        self.lock = threading.RLock()
        self.task = None
        self.status = {}
        self.status_at = 0.0
        self.map_pose = None
        self.map_pose_at = 0.0
        self.local = {}
        self.cloud = None
        self.cloud_at = 0.0
        self.last_algorithm = "fast_livo2"
        self.inputs = {"lidar": deque(maxlen=1000), "imu": deque(maxlen=1000)}
        self.input_counts = {"lidar": 0, "imu": 0}
        self.latest_imu_stamp = None
        self.owned_subscriptions = []
        self.odom_subscriptions = []
        self.pause_client = self.create_client(Pause, "/rosbag2_player/pause")
        self.resume_client = self.create_client(Resume, "/rosbag2_player/resume")
        self.rate_client = self.create_client(SetRate, "/rosbag2_player/set_rate")
        self.get_rate_client = self.create_client(GetRate, "/rosbag2_player/get_rate")
        self.paused_client = self.create_client(IsPaused, "/rosbag2_player/is_paused")

    def configure_task(self, task):
        with self.lock:
            self.task = task
            if task is not None:
                self.last_algorithm = task.get("algorithm", "fast_livo2")
                self.local.clear()
                self.cloud = None
                self.cloud_at = 0.0
                self.status = {}
                self.status_at = 0.0
                self.map_pose = None
                self.map_pose_at = 0.0
                for samples in self.inputs.values():
                    samples.clear()
                self.input_counts = {"lidar": 0, "imu": 0}
                self.latest_imu_stamp = None
        # ROS entity changes can wait for the executor. Keep callback locks free.
        for subscription in self.odom_subscriptions + self.owned_subscriptions:
            self.destroy_subscription(subscription)
        self.odom_subscriptions.clear()
        self.owned_subscriptions.clear()
        if task is None:
            return
        self.owned_subscriptions = [
            self.create_subscription(CustomMsg, "/livox/lidar", self.receive_lidar,
                                     qos_profile_sensor_data, raw=True),
            self.create_subscription(Imu, "/livox/imu", self.receive_imu,
                                     qos_profile_sensor_data),
            self.create_subscription(DiagnosticArray, "/mid360_localization/status",
                                     self.receive_status, QoSProfile(
                                         depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            self.create_subscription(PoseStamped, "/mid360_localization/map_pose",
                                     self.receive_map_pose, 10),
        ]
        map_localization = task.get("pipeline_kind", task.get("kind")) == "pcd_map"
        name = "fast_livo2" if map_localization else task.get("algorithm", "fast_livo2")
        topic = ALGORITHMS[name].topic_name
        self.odom_subscriptions.append(self.create_subscription(
            Odometry, f"/mid360_live/{topic}/odom",
            lambda message, algorithm=name: self.receive_odom(algorithm, message),
            qos_profile_sensor_data))
        # PCD localization draws the static map. An extra large-cloud reader
        # measurably stalls the mapper on this WSL DDS transport.
        if not map_localization:
            self.odom_subscriptions.append(self.create_subscription(
                PointCloud2, f"/mid360_live/{topic}/cloud_registered",
                lambda message, algorithm=name: self.receive_cloud(algorithm, message),
                qos_profile_sensor_data))

    def receive_cloud(self, name, message):
        now = time.monotonic()
        with self.lock:
            current = self.local.get(name)
            if not current or now - self.cloud_at < .8 or not self.task:
                return
            origin, yaw0 = current["origin"], current["yaw0"]
        fields = {field.name: field for field in message.fields}
        if not message.width or not message.height or not {"x", "y"} <= fields.keys():
            return
        try:
            coordinates = []
            for axis in ("x", "y"):
                field = fields[axis]
                code = {7: "f4", 8: "f8"}.get(field.datatype)
                if code is None:
                    return
                coordinates.append(np.ndarray(
                    (message.height, message.width),
                    dtype=(">" if message.is_bigendian else "<") + code,
                    buffer=message.data, offset=field.offset,
                    strides=(message.row_step, message.point_step)).ravel())
            xy = np.column_stack(coordinates)
            xy = xy[np.isfinite(xy).all(axis=1)]
            if len(xy) > 12000:
                xy = xy[::int(np.ceil(len(xy) / 12000))]
            xy = (xy - np.array(origin[:2])) * 100
            angle = math.radians(yaw0)
            rotation = np.array([[math.cos(angle), -math.sin(angle)],
                                 [math.sin(angle), math.cos(angle)]])
            projected = (xy @ rotation).astype("<f4")
            with self.lock:
                self.cloud = {"points_cm_b64": base64.b64encode(projected.tobytes()).decode("ascii"),
                              "updated_at": now}
                self.cloud_at = now
        except (ValueError, BufferError):
            return

    def receive_lidar(self, _message):
        with self.lock:
            if not self.task:
                return
            self.inputs["lidar"].append(time.monotonic())
            self.input_counts["lidar"] += 1

    def receive_imu(self, message):
        with self.lock:
            if not self.task:
                return
            self.inputs["imu"].append(time.monotonic())
            self.input_counts["imu"] += 1
            self.latest_imu_stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

    def receive_odom(self, name, message):
        position = message.pose.pose.position
        values = (position.x, position.y, position.z)
        yaw = yaw_degrees(message.pose.pose.orientation)
        now = time.monotonic()
        if not all(math.isfinite(value) for value in values) or yaw is None:
            with self.lock:
                if name in self.local:
                    self.local[name]["invalid"] = True
            return
        with self.lock:
            if not self.task:
                return
            current = self.local.get(name)
            if current is None or current.get("frame") != message.header.frame_id:
                current = {"origin": values, "yaw0": yaw, "trace": deque(maxlen=2500)}
                self.local[name] = current
            displacement = tuple((value - origin) * 100.0
                        for value, origin in zip(values, current["origin"]))
            angle = math.radians(current["yaw0"])
            xyz = (round(math.cos(angle) * displacement[0] + math.sin(angle) * displacement[1], 2),
                   round(-math.sin(angle) * displacement[0] + math.cos(angle) * displacement[1], 2),
                   round(displacement[2], 2))
            heading = (yaw - current["yaw0"] + 180.0) % 360.0 - 180.0
            current.update({"x_cm": xyz[0], "y_cm": xyz[1], "z_cm": xyz[2],
                            "yaw_deg": round(heading, 2), "updated_at": now,
                            "frame": message.header.frame_id, "invalid": False,
                            "sensor_stamp": message.header.stamp.sec + message.header.stamp.nanosec * 1e-9})
            if not current["trace"] or math.hypot(
                    xyz[0] - current["trace"][-1][0], xyz[1] - current["trace"][-1][1]) >= 0.5:
                current["trace"].append([xyz[0], xyz[1], round(heading, 2)])

    def receive_status(self, message):
        for item in message.status:
            if item.name != "mid360_map_localization":
                continue
            with self.lock:
                self.status = {pair.key: pair.value for pair in item.values}
                self.status_at = time.monotonic()

    def receive_map_pose(self, message):
        p = message.pose.position
        yaw = yaw_degrees(message.pose.orientation)
        if (message.header.frame_id != "map" or yaw is None
                or not all(math.isfinite(value) for value in (p.x, p.y, p.z))):
            with self.lock:
                if self.map_pose:
                    self.map_pose["invalid"] = True
            return
        with self.lock:
            self.map_pose = {"x_cm": round(p.x * 100, 2), "y_cm": round(p.y * 100, 2),
                             "z_cm": round(p.z * 100, 2), "yaw_deg": round(yaw, 2)}
            self.map_pose_at = time.monotonic()

    @staticmethod
    def _frequency(samples, now):
        if not samples or now - samples[-1] >= 1.0:
            return 0.0
        recent = [value for value in samples if now - value <= 2.0]
        if len(recent) < 2:
            return 0.0
        return round((len(recent) - 1) / max(recent[-1] - recent[0], 0.001), 1)

    def snapshot(self, process_state, playback, log_path, events):
        now = time.monotonic()
        with self.lock:
            task = dict(self.task) if self.task else None
            name = task.get("algorithm", "fast_livo2") if task else self.last_algorithm
            local = self.local.get(name)
            local_pose = dict(local) if local else None
            sensor_lag = None
            if local_pose is not None:
                local_pose["trace"] = list(local_pose["trace"])
                age = now - local_pose.get("updated_at", now)
                local_pose["age_s"] = round(age, 2)
                local_pose["valid"] = task is not None and age < 1.0 and not local_pose.get("invalid")
                stamp = local_pose.pop("sensor_stamp", None)
                if stamp and self.latest_imu_stamp:
                    sensor_lag = max(0, self.latest_imu_stamp - stamp)
                    local_pose["sensor_lag_s"] = round(sensor_lag, 2)
                    local_pose["valid"] = local_pose["valid"] and sensor_lag < 1.0
            map_pose = dict(self.map_pose) if self.map_pose else None
            map_age = now - self.map_pose_at if map_pose else math.inf
            if map_pose is not None:
                map_pose["age_s"] = round(map_age, 2)
                map_pose["valid"] = (task is not None and not map_pose.get("invalid") and
                                      self.status.get("state") == "TRACKING"
                                      and now - self.status_at < 1.0 and map_age < 1.0)
            input_data = {}
            for key, samples in self.inputs.items():
                age = now - samples[-1] if samples else None
                input_data[key] = {
                    "hz": self._frequency(samples, now),
                    "age_s": round(age, 2) if age is not None else None,
                    "count": self.input_counts[key],
                    "valid": age is not None and age < 1.0,
                }
            status = dict(self.status)
            status_age = now - self.status_at if self.status_at else math.inf
            cloud = dict(self.cloud) if self.cloud else None
            if cloud:
                cloud["age_s"] = round(now - cloud.pop("updated_at"), 2)
        state = process_state
        if task and process_state not in {"ERROR", "STOPPED", "STOPPING", "PAUSED", "COMPLETE"}:
            if task.get("pipeline_kind") == "pcd_map" or task.get("kind") == "pcd_map":
                state = status.get("state", "INITIALIZING")
                if status_age >= 1.0 and process_state not in {"ERROR", "STOPPED"}:
                    state = "LOST"
            elif process_state not in {"ERROR", "STOPPED", "RECORDING", "PAUSED", "PLAYING", "COMPLETE"}:
                state = "TRACKING" if local_pose and local_pose.get("valid") else "WAITING"
        metrics = {}
        for key in ("inlier_ratio", "rmse_cm", "geometry_ratio", "processing_ms",
                    "sensor_lag_s", "confirmations", "required_confirmations",
                    "search_round", "search_iterations", "search_candidates",
                    "search_processing_ms"):
            value = status.get(key)
            try:
                number = float(value)
                metrics[key] = number if math.isfinite(number) else None
            except (TypeError, ValueError):
                if value is not None:
                    metrics[key] = str(value)
        if task and task.get("pipeline_kind", task.get("kind")) != "pcd_map":
            metrics["sensor_lag_s"] = round(sensor_lag, 2) if sensor_lag is not None else None
        return {
            "task": {key: value for key, value in task.items()
                     if key not in {"config_document", "config_yaml", "params_yaml"}} if task else None,
            "state": state,
            "process_state": process_state,
            "reason": ("算法数据积压" if task and sensor_lag is not None and sensor_lag >= 1.0
                       and task.get("pipeline_kind", task.get("kind")) != "pcd_map"
                       else status.get("reason", "")),
            "local_pose": local_pose,
            "map_pose": map_pose,
            "inputs": input_data,
            "metrics": metrics,
            "cloud": cloud,
            "playback": playback,
            "log_directory": str(log_path) if log_path else "",
            "events": events[-30:],
            "updated_unix": time.time(),
        }

    def _service_call(self, client, request, timeout=3.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError("bag 播放控制服务尚未就绪")
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not future.done():
            raise RuntimeError("bag 播放器响应超时")
        result = future.result()
        if result is None:
            raise RuntimeError("bag 播放器控制失败")
        return result

    def playback_command(self, action, value=None):
        if action == "pause":
            self._service_call(self.pause_client, Pause.Request())
            return {"paused": True}
        if action == "resume":
            self._service_call(self.resume_client, Resume.Request())
            return {"paused": False}
        if action == "rate":
            rate = float(value)
            if not math.isfinite(rate) or not RATE_MIN <= rate <= RATE_MAX:
                raise ValueError(f"回放速度范围为 {RATE_MIN:.1f} 至 {RATE_MAX:.1f} 倍")
            request = SetRate.Request()
            request.rate = rate
            if not self._service_call(self.rate_client, request).success:
                raise RuntimeError("bag 播放器拒绝了该速度设置")
            return {"rate": rate}
        if action == "status":
            paused = self._service_call(self.paused_client, IsPaused.Request()).paused
            rate = self._service_call(self.get_rate_client, GetRate.Request()).rate
            return {"paused": paused, "rate": rate}
        raise ValueError("未知 bag 控制操作")


class DesktopService:
    def __init__(self, project_root, token):
        self.project_root = Path(project_root).resolve()
        self.token = token
        self.node = None
        self.executor_thread = None
        self.processes = None
        self.task = None
        self.process_state = "STOPPED"
        self.playback = {"paused": True, "rate": 1.0}
        self.log_directory = None
        self.events = EventLog(maxlen=250)
        self.clients = set()
        self.lock = asyncio.Lock()
        self.last_client_at = time.monotonic()
        self.shutdown_requested = False
        self.checked_exits = set()
        self.recording_result = None

    def catalog(self):
        return {
            "algorithms": [{"id": name, "label": item.label,
                            "family": item.family,
                            "advanced": name in {"fast_lio_weighted",
                                "fast_livo2_manual_map", "fast_livo2_manual_weighted"}}
                           for name, item in ALGORITHMS.items()],
            "modes": ["live", "fixed_map", "pcd_map", "replay", "record"],
            "workspace": str(self.project_root),
            "rate_range": [RATE_MIN, RATE_MAX],
        }

    @staticmethod
    def _validate_log_directory(task):
        if not task.get("log_directory"):
            raise ValueError("请选择运行数据目录")
        directory = Path(_wsl_path(task.get("log_directory", ""))).resolve()
        if not directory.is_dir():
            raise ValueError(f"运行数据目录不存在 {directory}")
        task["log_directory"] = str(directory)
        return task

    def _config_path(self, task):
        return task.get("params_path", "")

    def _write_run_metadata(self, task):
        if not self.log_directory:
            return
        safe_task = {key: value for key, value in task.items()
                     if key not in {"config_document"}}
        (self.log_directory / "desktop-task.json").write_text(
            json.dumps(safe_task, ensure_ascii=False, indent=2, default=str) + "\n",
            encoding="utf-8")

    def _command(self, *arguments):
        return ["bash", str(self.project_root / "scripts/mid360_ros.sh"), *arguments]

    def _start_pipeline(self, task, no_driver):
        del no_driver
        script = str(self.project_root / "scripts/mid360_ros.sh")
        self.processes.start("pipeline", ["bash", *pipeline_command(script, task)])

    def _set_task(self, task):
        self.task = task
        self.process_state = "STARTING"
        self.playback = {"paused": True, "rate": task.get("playback_rate", 1.0)}
        self.node.configure_task(task)
        self.checked_exits.clear()
        self.recording_result = None

    async def _wait_pipeline(self, task, timeout=90):
        topic = ALGORITHMS[task["algorithm"]].topic_name
        deadline = time.monotonic() + timeout
        self.events.append("正在等待 ROS 算法和话题就绪")
        while time.monotonic() < deadline:
            self.processes.check()
            ready = self.node.count_publishers(f"/mid360_live/{topic}/odom") > 0
            if task.get("pipeline_kind") == "pcd_map":
                ready = ready and self.node.count_publishers("/mid360_localization/status") > 0
            if ready:
                return
            await asyncio.sleep(.25)
        raise RuntimeError("算法启动超时，请检查该次运行日志")

    async def _wait_player(self, timeout=45):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.processes.check()
            if self.node.paused_client.service_is_ready() and self.node.get_rate_client.service_is_ready():
                return
            await asyncio.sleep(.25)
        raise RuntimeError("bag 播放控制服务启动超时")

    def _start_recording(self, task):
        if task["driver"] and not (
                self.node.count_publishers("/livox/lidar")
                or self.node.count_publishers("/livox/imu")):
            self.processes.start("driver", self._command("driver"))
            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline:
                time.sleep(0.05)
                if (self.node.count_publishers("/livox/lidar")
                        or self.node.count_publishers("/livox/imu")):
                    break
        script = str(self.project_root / "scripts/mid360_ros.sh")
        self.processes.start("recorder", ["bash", *raw_record_command(script, task["output_path"])])
        self.process_state = "RECORDING"

    async def start_task(self, payload):
        async with self.lock:
            if self.task is not None:
                raise RuntimeError("当前任务仍在运行，请先停止再切换")
            task = await asyncio.to_thread(
                lambda: self._validate_log_directory(normalize_task(payload)))
            log_directory = Path(task["log_directory"])
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            self.log_directory = log_directory / f"mid360_desktop_{stamp}_{os.getpid()}"
            await asyncio.to_thread(self.log_directory.mkdir, parents=True, exist_ok=False)
            self.processes = Processes(self.log_directory)
            self.processes.environment.update({
                "OPENBLAS_NUM_THREADS": "1",
                "ROS_LOCALHOST_ONLY": os.environ.get("ROS_LOCALHOST_ONLY", "1"),
            })
            await asyncio.to_thread(self._set_task, task)
            await asyncio.to_thread(self._write_run_metadata, task)
            self.events.clear()
            self.events.append(f"任务启动请求已验证，日志目录 {self.log_directory}")
            try:
                if task["kind"] == "record":
                    await asyncio.to_thread(self._start_recording, task)
                elif task["kind"] == "replay":
                    await asyncio.to_thread(self._start_pipeline, task, no_driver=True)
                    await self._wait_pipeline(task)
                    player = bag_player_command(task["bag_path"], task["playback_rate"])
                    await asyncio.to_thread(self.processes.start, "bag_player", player)
                    await self._wait_player()
                    self.process_state = "PAUSED"
                    self.playback = {"paused": True, "rate": task["playback_rate"]}
                else:
                    await asyncio.to_thread(self._start_pipeline, task, no_driver=not task["driver"])
            except Exception:
                await asyncio.to_thread(self.processes.stop, {"pipeline": 20})
                self.processes = None
                self.task = None
                self.node.configure_task(None)
                self.process_state = "ERROR"
                raise
            self.events.append("任务进程已启动")
            return {"task": task["kind"], "log_directory": str(self.log_directory)}

    async def stop_task(self):
        async with self.lock:
            if self.processes:
                self.process_state = "STOPPING"
                timeout = {"pipeline": 20}
                if self.task and self.task["kind"] == "record":
                    timeout["recorder"] = 120
                await asyncio.to_thread(self.processes.stop, timeout)
                self.processes = None
            old_task = self.task
            if old_task and old_task["kind"] == "record":
                self.events.append("录制进程已停止，正在核对 bag 写入结果")
                try:
                    output = Path(old_task["output_path"])
                    _bag_topics(output)
                    counts = await asyncio.to_thread(recorded_counts, output)
                    self.recording_result = {"valid": all(counts.values()),
                                             "counts": counts, "path": str(output)}
                    self.events.append("录制核对结果 " + json.dumps(self.recording_result, ensure_ascii=False))
                except Exception as error:
                    self.recording_result = {"valid": False, "error": str(error),
                                             "path": old_task["output_path"]}
                    self.events.append(f"录制核对失败 {error}")
                if self.log_directory:
                    (self.log_directory / "recording-result.json").write_text(
                        json.dumps(self.recording_result, ensure_ascii=False, indent=2), encoding="utf-8")
            self.task = None
            self.node.configure_task(None)
            self.process_state = "STOPPED"
            self.playback = {"paused": True, "rate": 1.0}
            self.events.append("任务已停止")
            return {"stopped": True, "recording": self.recording_result}

    def _read_process_logs(self):
        if not self.log_directory or not self.log_directory.exists():
            return []
        lines = []
        for path in sorted(self.log_directory.glob("*.log")):
            try:
                with path.open("rb") as stream:
                    stream.seek(max(0, path.stat().st_size - 12000))
                    tail = stream.read().decode("utf-8", "replace").splitlines()[-25:]
            except OSError:
                continue
            lines.extend(f"{path.stem}  {line}" for line in tail)
        return lines[-80:]

    async def command(self, name, payload):
        if name == "catalog":
            return self.catalog()
        if name == "validate":
            task = await asyncio.to_thread(
                lambda: self._validate_log_directory(normalize_task(payload)))
            return {"valid": True, "kind": task["kind"], "algorithm": task.get("algorithm", "")}
        if name == "start":
            return await self.start_task(payload)
        if name == "stop":
            return await self.stop_task()
        if name == "playback":
            if not self.task or self.task["kind"] != "replay":
                raise RuntimeError("当前没有 bag 回放任务")
            result = await asyncio.to_thread(self.node.playback_command,
                                             payload.get("action"), payload.get("rate"))
            self.playback.update(result)
            if "paused" in result:
                self.process_state = "PAUSED" if result["paused"] else "PLAYING"
            return self.playback
        if name == "map_preview":
            path = _wsl_path(payload.get("path", ""))
            pcd = Path(path).resolve(strict=True)
            if pcd.suffix.lower() != ".pcd" or not pcd.is_file():
                raise ValueError("地图预览需要已有的 .pcd 文件")
            preview = await asyncio.to_thread(make_preview, str(pcd))
            preview["path"] = str(pcd)
            return preview
        if name == "shutdown":
            await self.stop_task()
            self.shutdown_requested = True
            return {"shutdown": True}
        if name == "heartbeat":
            self.last_client_at = time.monotonic()
            return {"alive": True}
        raise ValueError("未知控制命令")

    async def _send(self, client, value):
        reader, writer, lock = client
        del reader
        async with lock:
            writer.write((json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n")
                         .encode("utf-8"))
            await asyncio.wait_for(writer.drain(), timeout=5)

    async def stream_handler(self, reader, writer):
        client = (reader, writer, asyncio.Lock())
        operations = set()
        try:
            raw = await asyncio.wait_for(reader.readline(), timeout=5)
            hello = json.loads(raw)
            if hello.get("type") != "authenticate" or hello.get("token") != self.token:
                await self._send(client, {"type": "error", "error": "认证失败"})
                return
            self.clients.add(client)
            self.last_client_at = time.monotonic()
            await self._send(client, {"type": "authenticated", "catalog": self.catalog()})
            await self._send(client, {"type": "telemetry", "data": self.snapshot()})
            while raw := await reader.readline():
                message = {}
                try:
                    message = json.loads(raw)
                    self.last_client_at = time.monotonic()
                    if message.get("type") == "heartbeat":
                        self.last_client_at = time.monotonic()
                        await self._send(client, {"type": "heartbeat", "at": time.time()})
                        continue
                    operation = asyncio.create_task(self.handle_command(client, message))
                    operations.add(operation)
                    operation.add_done_callback(operations.discard)
                except Exception as error:
                    await self._send(client, {"type": "response",
                        "id": message.get("id") if isinstance(message, dict) else None,
                        "ok": False, "error": str(error)})
        except Exception as error:
            if not isinstance(error, asyncio.CancelledError):
                self.events.append(f"桌面连接结束 {error}")
        finally:
            self.clients.discard(client)
            writer.close()
            try:
                await writer.wait_closed()
            except OSError:
                pass
            if operations:
                await asyncio.gather(*operations, return_exceptions=True)

    async def handle_command(self, client, message):
        try:
            result = await self.command(message.get("command", ""), message.get("payload") or {})
            response = {"type": "response", "id": message.get("id"), "ok": True, "data": result}
        except Exception as error:
            response = {"type": "response", "id": message.get("id"), "ok": False, "error": str(error)}
        try:
            await self._send(client, response)
        except (OSError, asyncio.TimeoutError):
            pass

    def snapshot(self):
        result = self.node.snapshot(self.process_state, dict(self.playback),
                                    self.log_directory, list(self.events))
        result["recording"] = self.recording_result
        return result

    async def broadcaster(self):
        last_process_check = 0.0
        last_log_check = 0.0
        while not self.shutdown_requested:
            now = time.monotonic()
            if self.processes and self.process_state != "STOPPING" and now - last_process_check >= 0.5:
                last_process_check = now
                for name, process, log_path in list(self.processes.children):
                    code = process.poll()
                    if code is None:
                        continue
                    if name in self.checked_exits:
                        continue
                    self.checked_exits.add(name)
                    if name == "bag_player" and code == 0:
                        self.process_state = "COMPLETE"
                        self.events.append("bag 已播放完成")
                    else:
                        self.process_state = "ERROR"
                        tail = "\n".join(log_path.read_text(errors="replace").splitlines()[-8:])
                        self.events.append(f"{name} 进程已退出，代码 {code}，{tail}")
                        await self.stop_task()
                        self.process_state = "ERROR"
                        break
            if now - last_log_check >= 1.0:
                last_log_check = now
                if self.task and self.task["kind"] == "record" and self.log_directory:
                    for line in self._read_process_logs()[-10:]:
                        if any(key in line for key in ("数据检查", "低频警告", "录制结果", "录制失败")):
                            if not self.events or not self.events[-1].endswith("  " + line):
                                self.events.append(line)
            if self.clients:
                payload = {"type": "telemetry", "data": self.snapshot()}
                await asyncio.gather(*(self._send(client, payload)
                                       for client in list(self.clients)), return_exceptions=True)
            if self.task and now - self.last_client_at > HEARTBEAT_TIMEOUT:
                self.events.append("桌面连接丢失，已自动停止任务")
                await self.stop_task()
                self.last_client_at = now
            if not self.clients and not self.task and now - self.last_client_at > IDLE_TIMEOUT:
                self.shutdown_requested = True
                break
            await asyncio.sleep(0.2)


async def run_service(args):
    app = DesktopService(args.project_root, args.token)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    server = None
    try:
        app.node = TelemetryNode()
        def spin():
            try:
                rclpy.spin(app.node)
            except ExternalShutdownException:
                pass
        app.executor_thread = threading.Thread(target=spin, daemon=True)
        app.executor_thread.start()
        loop = asyncio.get_running_loop()
        for number in (signal.SIGTERM, signal.SIGINT):
            loop.add_signal_handler(number, lambda: setattr(app, "shutdown_requested", True))
        server = await asyncio.start_server(app.stream_handler, "127.0.0.1", args.port,
                                            limit=16 * 1024 * 1024)
        port = server.sockets[0].getsockname()[1]
        print("READY " + json.dumps({"host": "127.0.0.1", "port": port}), flush=True)
        await app.broadcaster()
    finally:
        if server:
            server.close()
            await server.wait_closed()
        if app.node:
            await app.stop_task()
        rclpy.shutdown()
        if app.executor_thread:
            app.executor_thread.join(timeout=5)
        if app.node:
            app.node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project-root", type=Path, default=ROOT)
    parser.add_argument("--token", required=True)
    parser.add_argument("--port", type=int, default=0)
    args = parser.parse_args()
    try:
        asyncio.run(run_service(args))
    except KeyboardInterrupt:
        pass
    except Exception:
        traceback.print_exc()
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
