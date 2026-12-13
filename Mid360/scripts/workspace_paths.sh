#!/usr/bin/env bash
# Sourced by the build and runtime entry points.
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
workspace="${MID360_WORKSPACE:-$project_dir/../.workspaces/mid360}"
workspace="$(realpath -m -- "$workspace")"
livox_ws="$(realpath -m -- "${MID360_LIVOX_WS:-$workspace}")"
livo_ws="$(realpath -m -- "${MID360_LIVO_WS:-$workspace}")"
sdk_prefix="${MID360_SDK_PREFIX:-$workspace/deps/sdk}"
ros_setup="${MID360_ROS_SETUP:-/opt/ros/humble/setup.bash}"
export MID360_WORKSPACE="$workspace"
export MID360_LIVOX_WS="$livox_ws"
export MID360_LIVO_WS="$livo_ws"
