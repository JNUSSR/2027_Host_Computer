"""Validate the actual recorder using synthetic ROS messages without a MID360."""

import argparse
import asyncio
from datetime import datetime
import json
from pathlib import Path
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rclpy
from livox_ros_driver2.msg import CustomMsg
from sensor_msgs.msg import Imu
from rclpy.executors import ExternalShutdownException
from wsl_backend import DesktopService, ROOT, TelemetryNode


async def check(output):
    output.mkdir(parents=True, exist_ok=True)
    service = DesktopService(ROOT, "synthetic-test")
    rclpy.init()
    service.node = TelemetryNode()
    imu_publisher = service.node.create_publisher(Imu, "/livox/imu", 10)
    lidar_publisher = service.node.create_publisher(CustomMsg, "/livox/lidar", 10)
    counter = 0

    def publish():
        nonlocal counter
        counter += 1
        stamp = service.node.get_clock().now().to_msg()
        imu = Imu()
        imu.header.stamp = stamp
        imu.orientation.w = 1.0
        imu.linear_acceleration.z = 9.81
        imu_publisher.publish(imu)
        if counter % 20 == 0:
            cloud = CustomMsg()
            cloud.header.stamp = stamp
            cloud.header.frame_id = "livox_frame"
            lidar_publisher.publish(cloud)

    timer = service.node.create_timer(.005, publish)

    def spin():
        try:
            rclpy.spin(service.node)
        except ExternalShutdownException:
            pass

    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    result = None
    try:
        await service.start_task({"kind": "record", "driver": False,
            "log_directory": str(output), "output_directory": str(output),
            "bag_name": "synthetic_" + datetime.now().strftime("%Y%m%d_%H%M%S")})
        deadline = time.monotonic() + 45
        while time.monotonic() < deadline:
            await asyncio.sleep(.5)
            files = list(Path(service.task["output_path"]).glob("*.db3"))
            if files and files[0].stat().st_size > 4096:
                break
            service.processes.check()
        await asyncio.sleep(3)
        result = await service.stop_task()
        assert result["recording"]["valid"], result
        assert result["recording"]["counts"]["/livox/imu"] > 100, result
        assert result["recording"]["counts"]["/livox/lidar"] > 1, result
        for _name, process, _path in [] if service.processes is None else service.processes.children:
            assert process.poll() is not None
        (output / "recording-report.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
        print(json.dumps(result, indent=2))
    finally:
        if service.task:
            await service.stop_task()
        service.node.destroy_timer(timer)
        rclpy.shutdown()
        thread.join(timeout=5)
        service.node.destroy_node()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    asyncio.run(check(parser.parse_args().output))
