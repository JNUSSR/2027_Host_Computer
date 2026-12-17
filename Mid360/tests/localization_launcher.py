#!/usr/bin/env python3
"""Smoke-test the public localize entry point and pre-hardware map validation."""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import yaml

PROJECT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--global", dest="global_mode", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    config = args.output / "valid.yaml"
    parameters = {"map_pcd": str(args.map),
                  "initial_pose": {"x_cm": 0, "y_cm": 0, "z_cm": 0, "yaw_deg": 0}}
    if args.global_mode:
        parameters = {"map_pcd": str(args.map), "initialization_mode": "global"}
    config.write_text(yaml.safe_dump({"/**": {"ros__parameters": parameters}}))
    environment = dict(os.environ, ROS_DOMAIN_ID="183",
        LIVO_FIXED_MAP_INPUT="/does/not/exist.map",
        LIVO_FIXED_MAP_OUTPUT="/must/not/write.map",
        LIVO_OBSERVATIONS_OUTPUT="/must/not/write.bin")
    command = ["bash", str(PROJECT / "scripts/mid360_ros.sh"), "localize",
               "--config", str(config), "--no-driver", "--log-root", str(args.output)]
    log_path = args.output / "launcher.log"
    log = log_path.open("w")
    process = subprocess.Popen(command, env=environment, stdout=log,
                               stderr=subprocess.STDOUT, start_new_session=True)
    groups = set()
    try:
        deadline = time.monotonic() + 120
        while True:
            if process.poll() is not None:
                raise AssertionError("Launcher exited before readiness")
            directories = list(args.output.glob("mid360_localize_*"))
            if directories:
                directory = directories[0]
                if (directory / "fast_livo2.log").exists() and (directory / "converter.log").exists():
                    break
            if time.monotonic() > deadline:
                raise AssertionError("Launcher did not start pipeline")
            time.sleep(.1)
        time.sleep(2)
        if process.poll() is not None:
            raise AssertionError("Launcher pipeline exited")
        assert not (directory / "driver.log").exists(), "--no-driver started hardware"
        table = subprocess.check_output(["ps", "-eo", "pid=,ppid=,pgid="], text=True)
        groups = {int(row.split()[2]) for row in table.splitlines()
                  if int(row.split()[1]) == process.pid}
        assert len(groups) == 3, f"Expected localizer, converter and mapper groups, got {groups}"
        os.killpg(process.pid, signal.SIGINT)
        assert process.wait(timeout=20) == 0, "Launcher did not exit cleanly"
        for group in groups:
            try:
                os.killpg(group, 0)
            except ProcessLookupError:
                continue
            raise AssertionError(f"Child process group {group} survived shutdown")
        assert ("SEARCHING" if args.global_mode else "INITIALIZING") in log_path.read_text(), \
            "No status display"
        assert "not/exist.map" not in (directory / "fast_livo2.log").read_text(), \
            "Legacy map environment reached mapper"
        assert (directory / "effective.yaml").exists() and (directory / "run.json").exists()
        effective = (directory / "effective.yaml").read_text()
        assert "initial_pose.x_cm: 0.00" in effective
        assert "fine_leaf_cm: 12.00" in effective
        metadata = json.loads((directory / "run.json").read_text())
        assert metadata["config_length_unit"] == "cm"
        assert metadata["ros_position_unit"] == "m"
        assert metadata["initialization_mode"] == ("global" if args.global_mode else "manual")
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        for group in groups:
            try:
                os.killpg(group, signal.SIGKILL)
            except ProcessLookupError:
                pass
        log.close()
    invalid = args.output / "invalid.pcd"
    invalid.write_text("VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                       "WIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA ascii\n0 0 0\n")
    parameters["map_pcd"] = str(invalid)
    config = args.output / "invalid.yaml"
    config.write_text(yaml.safe_dump({"/**": {"ros__parameters": parameters}}))
    invalid_root = args.output / "invalid_run"
    result = subprocess.run(
        ["bash", str(PROJECT / "scripts/mid360_ros.sh"), "localize", "--config", str(config),
         "--no-driver", "--log-root", str(invalid_root)],
        env=environment, capture_output=True, text=True, timeout=60)
    (args.output / "invalid_launcher.log").write_text(result.stdout + result.stderr)
    assert result.returncode != 0, "Invalid map unexpectedly succeeded"
    assert not list(invalid_root.rglob("fast_livo2.log")), "Invalid map started mapper"
    assert not list(invalid_root.rglob("converter.log")), "Invalid map started converter"
    assert not list(invalid_root.rglob("driver.log")), "Invalid map started hardware"
    report = {"passed": True, "clean_shutdown": True, "legacy_environment_cleared": True,
              "invalid_map_stopped_before_pipeline": True,
              "initialization_mode": "global" if args.global_mode else "manual"}
    (args.output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
