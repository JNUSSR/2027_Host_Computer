"""Route source-relative algorithm outputs into the persistent data mount."""
from pathlib import Path
import shutil
import sys
sys.path.insert(0, "/opt/mid360/scripts")
from algorithm_catalog import ALGORITHMS

for name, algorithm in ALGORITHMS.items():
    for directory in ("Log", "PCD"):
        path = algorithm.source / directory
        if path.is_symlink() or path.is_file():
            path.unlink()
        elif path.is_dir():
            shutil.rmtree(path)
        path.symlink_to(Path("/data/algorithms") / name / directory, target_is_directory=True)
ros_log = Path("/root/.ros/log")
ros_log.parent.mkdir(parents=True, exist_ok=True)
if ros_log.is_dir() and not ros_log.is_symlink():
    shutil.rmtree(ros_log)
elif ros_log.exists() or ros_log.is_symlink():
    ros_log.unlink()
ros_log.symlink_to("/data/logs", target_is_directory=True)
