#!/usr/bin/env python3
"""Exercise manual map recording, reconstruction and fixed-map replay."""

import argparse
import json
import os
from pathlib import Path
import re
import struct
import subprocess
from types import SimpleNamespace

import rclpy
from replay_regression import PROJECT, difference, run_case, workspace_environment


def select_half(source, destination):
    data = source.read_bytes()
    end = data.index(b"DATA binary\n") + len(b"DATA binary\n")
    header, body = data[:end], data[end:]
    if b"FIELDS x y z\n" not in header or len(body) % 12:
        raise RuntimeError("Unexpected PCD layout")
    points = list(struct.iter_unpack("<fff", body))
    median = sorted(point[0] for point in points)[len(points) // 2]
    retained = [point for point in points if point[0] <= median]
    lines = [
        "# .PCD v0.7", "VERSION 0.7", "FIELDS x y z", "SIZE 4 4 4",
        "TYPE F F F", "COUNT 1 1 1", f"WIDTH {len(retained)}",
        "HEIGHT 1", "VIEWPOINT 0 0 0 1 0 0 0", f"POINTS {len(retained)}", "DATA binary",
    ]
    with destination.open("wb") as stream:
        stream.write(("\n".join(lines) + "\n").encode())
        for point in retained:
            stream.write(struct.pack("<fff", *point))
    return len(points), len(retained)


def average_frame_time(log):
    times = re.findall(r"Average Total Time\s+\|\s+([0-9.]+)", log.read_text())
    if not times:
        raise RuntimeError(f"No frame timing in {log}")
    return float(times[-1])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--workspace", type=Path, default=PROJECT.parent / ".workspaces/mid360")
    parser.add_argument("--duration", type=float, default=20.0)
    parser.add_argument("--rate", type=float, default=0.5)
    parser.add_argument("--domain", type=int, default=185)
    args = parser.parse_args()
    if args.duration <= 0 or args.rate <= 0:
        parser.error("duration and rate must be positive")
    args.output.mkdir(parents=True, exist_ok=False)
    args.output = args.output.resolve()
    archive = args.output / "observations.bin"
    original_map = args.output / "original.map"
    reconstructed_map = args.output / "reconstructed.map"
    clean_map = args.output / "selected.map"
    cloud = args.output / "all.pcd"
    selected = args.output / "selected.pcd"
    tool = args.workspace / "install/fast_livo2_manual_map/lib/fast_livo2_manual_map/manual_map_tool"
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY="1",
                      RMW_IMPLEMENTATION="rmw_cyclonedds_cpp")
    env = workspace_environment(args.workspace)
    options = SimpleNamespace(workspace=args.workspace, reference_root=PROJECT,
                              reference_workspace=args.workspace, bag=args.bag, output=args.output,
                              duration=args.duration, rate=args.rate, livo_extra_args=[])
    rclpy.init()
    try:
        map_env = dict(env, LIVO_OBSERVATIONS_OUTPUT=str(archive), LIVO_FIXED_MAP_OUTPUT=str(original_map))
        mapping = run_case(options, "fast_livo2_manual_map", "mapping", False, map_env)
        subprocess.run([str(tool), "export", str(archive), str(cloud)], env=env, check=True)
        subprocess.run([str(tool), "build", str(archive), str(cloud), str(reconstructed_map)], env=env, check=True)
        total, kept = select_half(cloud, selected)
        subprocess.run([str(tool), "build", str(archive), str(selected), str(clean_map)], env=env, check=True)
        if original_map.read_bytes() != reconstructed_map.read_bytes():
            raise RuntimeError("Reconstructed full map differs from original fixed map")
        baseline = run_case(options, "fast_livo2", "fixed_baseline", False,
                            dict(env, LIVO_FIXED_MAP_INPUT=str(original_map)))
        clean = run_case(options, "fast_livo2_manual_map", "fixed_selected", False,
                         dict(env, LIVO_FIXED_MAP_INPUT=str(clean_map)))
        options.livo_extra_args = [
            "-p", f"manual_weight.trusted_pcd:={selected}",
            "-p", "manual_weight.radius:=0.1",
            "-p", "manual_weight.unknown:=0.3",
            "-p", "manual_weight.trusted:=1.0",
        ]
        weighted = run_case(options, "fast_livo2_manual_weighted", "fixed_weighted", False,
                            dict(env, LIVO_FIXED_MAP_INPUT=str(original_map)))
        if "Loaded " not in (args.output / "fixed_weighted.log").read_text() or \
                "manual trusted points" not in (args.output / "fixed_weighted.log").read_text():
            raise RuntimeError("Manual trusted points were not loaded")
        report = {
            "full_reconstruction_byte_equal": True,
            "cloud_points": total,
            "selected_points": kept,
            "mapping_poses": len(mapping["poses"]),
            "fixed_baseline_poses": len(baseline["poses"]),
            "fixed_selected_poses": len(clean["poses"]),
            "fixed_weighted_poses": len(weighted["poses"]),
            "fixed_baseline_average_frame_s": average_frame_time(args.output / "fixed_baseline.log"),
            "fixed_weighted_average_frame_s": average_frame_time(args.output / "fixed_weighted.log"),
            "fixed_baseline_playback_span_s": baseline["playback_span_s"],
            "fixed_baseline_playback_wall_s": baseline["playback_wall_s"],
            "fixed_weighted_playback_span_s": weighted["playback_span_s"],
            "fixed_weighted_playback_wall_s": weighted["playback_wall_s"],
            "fixed_weighted_max_lateness_s": weighted["playback_max_lateness_s"],
            "selection_difference": difference(baseline, clean),
            "weight_difference": difference(baseline, weighted),
        }
        (args.output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report, indent=2))
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
