"""Check installed packages, messages, shared libraries and writable outputs."""
from pathlib import Path
import subprocess
import sys
from ament_index_python.packages import get_package_prefix
from rosidl_runtime_py.utilities import get_message
sys.path.insert(0, "/opt/mid360/scripts")
from algorithm_catalog import ALGORITHMS
from check_workspace import verify_prefix

executables = {name: algorithm.executable for name, algorithm in ALGORITHMS.items()}
executables.update(livox_ros_driver2="livox_ros_driver2_node", mid360_live="livox_cloud_converter",
                   fast_livo2_map_localizer="map_localizer")
for package, executable in executables.items():
    prefix = verify_prefix(package, get_package_prefix(package), "/opt/mid360_ws")
    binary = prefix / "lib" / package / executable
    if not binary.is_file():
        raise RuntimeError(f"Missing executable {binary}")
    result = subprocess.run(["ldd", str(binary)], capture_output=True, text=True, check=True)
    if "not found" in result.stdout:
        raise RuntimeError(f"Unresolved library for {binary}: {result.stdout}")
    print(f"OK {package}/{executable}")
for message in ("livox_ros_driver2/msg/CustomMsg", "sensor_msgs/msg/Imu", "nav_msgs/msg/Odometry"):
    get_message(message)
    print(f"OK {message}")
for algorithm in ALGORITHMS.values():
    for name in ("Log", "PCD"):
        path = algorithm.source / name
        if not path.resolve().is_relative_to("/data"):
            raise RuntimeError(f"Output is not persistent: {path}")
        marker = path / ".docker-smoke"
        marker.write_text("writable\n")
        marker.unlink()
print("Smoke check passed")
