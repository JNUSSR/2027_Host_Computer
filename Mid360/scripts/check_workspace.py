#!/usr/bin/env python3
"""Reject packages resolved from an unintended ROS overlay."""

from pathlib import Path
import sys


def verify_prefix(package, prefix, workspace):
    prefix = Path(prefix).resolve()
    install = (Path(workspace) / "install").resolve()
    if prefix != install and install not in prefix.parents:
        raise RuntimeError(
            f"{package} resolved to {prefix}, expected an installation under {install}. "
            "Source the intended workspace or rebuild it with scripts/build_workspace.sh."
        )
    return prefix


def check_packages(packages):
    from ament_index_python.packages import get_package_prefix

    for package, workspace in packages:
        prefix = verify_prefix(package, get_package_prefix(package), workspace)
        print(f"{package} -> {prefix}", file=sys.stderr)


if __name__ == "__main__":
    try:
        check_packages(argument.split("=", 1) for argument in sys.argv[1:])
    except Exception as error:
        print(f"MID360 workspace check failed: {error}", file=sys.stderr)
        sys.exit(1)
