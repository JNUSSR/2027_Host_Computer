"""Exercise all packaged algorithms with a local Livox bag."""
import argparse
import json
import os
from pathlib import Path
from types import SimpleNamespace
import time
import sys
import rclpy
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tests"))
from replay_regression import run_case, workspace_environment


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, required=True)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--duration", type=float, default=30)
    parser.add_argument("--rate", type=float, default=0.5)
    parser.add_argument("--domain", type=int, default=177)
    args = parser.parse_args()
    if args.duration <= 0 or args.rate <= 0:
        parser.error("duration and rate must be positive")
    args.workspace = Path(os.environ["MID360_WORKSPACE"])
    if args.output is None:
        args.output = Path("/data/logs") / time.strftime("docker_replay_%Y%m%d_%H%M%S")
    args.output.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY="1",
                      RMW_IMPLEMENTATION="rmw_cyclonedds_cpp")
    environment = workspace_environment(args.workspace)
    report = {"bag": str(args.bag), "duration_s": args.duration, "algorithms": {}}
    rclpy.init()
    try:
        for name in ("fast_lio", "fast_lio_weighted", "fast_livo2",
                     "fast_livo2_manual_map", "fast_livo2_manual_weighted"):
            record = run_case(args, name, name, False, environment)
            report["algorithms"][name] = {"poses": len(record["poses"]), "inputs": record["inputs"]}
            (args.output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    finally:
        rclpy.shutdown()
    print(json.dumps(report, indent=2), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
