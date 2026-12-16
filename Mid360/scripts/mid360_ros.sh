#!/usr/bin/env bash
set -eo pipefail

usage() {
  cat <<'EOF'
Usage:
  bash mid360_ros.sh driver
  bash mid360_ros.sh run fast_lio|fast_lio_weighted|fast_livo2|fast_livo2_manual_map|fast_livo2_manual_weighted [LAUNCH_ARGUMENTS...]
  bash mid360_ros.sh fastlio baseline|weighted
  bash mid360_ros.sh live [--algorithm fast_lio|fast_lio_weighted|fast_livo2|fast_livo2_manual_map|fast_livo2_manual_weighted|both] [--no-driver] [--fixed-map MAP_PATH]
  bash mid360_ros.sh localize --config LOCALIZATION_YAML [--no-driver]
  bash mid360_ros.sh record-raw BAG_PATH
  bash mid360_ros.sh record-odom BAG_PATH
  bash mid360_ros.sh play BAG_PATH
  bash mid360_ros.sh replay-compare BAG_PATH
  bash mid360_ros.sh info BAG_PATH
  bash mid360_ros.sh inspect BAG_PATH
  bash mid360_ros.sh topics
EOF
}

source "$(dirname -- "${BASH_SOURCE[0]}")/workspace_paths.sh"
sdk_prefix="${MID360_SDK_PREFIX:-$livox_ws/deps/sdk}"

export LD_LIBRARY_PATH="$sdk_prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
source "$ros_setup"
source "$livox_ws/install/setup.bash"
if [[ "$livo_ws" != "$livox_ws" ]]; then
  source "$livo_ws/install/setup.bash"
fi
set -u
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file://$project_dir/config/cyclonedds.xml}"

command="${1:-}"
if [[ "$command" == fastlio ]]; then
  case "${2:-}" in
    baseline) set -- run fast_lio "${@:3}" ;;
    weighted) set -- run fast_lio_weighted "${@:3}" ;;
    *) usage; exit 2 ;;
  esac
  command=run
fi
case "$command" in
  help|-h|--help)
    usage
    exit 0
    ;;
  driver)
    python3 "$project_dir/scripts/check_workspace.py" "livox_ros_driver2=$livox_ws"
    exec ros2 launch livox_ros_driver2 msg_MID360s_launch.py
    ;;
  run)
    algorithm="${2:-}"
    shift 2 || { usage; exit 2; }
    case "$algorithm" in
      fast_lio|fast_lio_weighted)
        python3 "$project_dir/scripts/check_workspace.py" "$algorithm=$livox_ws"
        mkdir -p "$project_dir/algorithms/$algorithm/PCD" "$project_dir/algorithms/$algorithm/Log"
        exec ros2 launch "$algorithm" mapping.launch.py rviz:=false "$@"
        ;;
      fast_livo2|fast_livo2_manual_map|fast_livo2_manual_weighted)
        python3 "$project_dir/scripts/check_workspace.py" \
          "$algorithm=$livo_ws" "mid360_live=$livox_ws"
        mkdir -p "$project_dir/algorithms/$algorithm/Log/"{pcd,image,result,Colmap/images,Colmap/sparse/0}
        exec ros2 launch mid360_live fast_livo2.launch.py "algorithm_package:=$algorithm" "$@"
        ;;
      *) usage; exit 2 ;;
    esac
    ;;
  live)
    shift
    exec python3 "$project_dir/scripts/live_coordinates.py" "$@"
    ;;
  localize)
    shift
    exec python3 "$project_dir/scripts/localize.py" "$@"
    ;;
  record-raw)
    [[ $# -ge 2 ]] || { usage; exit 2; }
    exec python3 "$project_dir/scripts/record_livox_bag.py" "$2"
    ;;
  record-odom)
    [[ $# -ge 2 ]] || { usage; exit 2; }
    exec ros2 bag record -o "$2" /Odometry
    ;;
  play)
    [[ $# -ge 2 ]] || { usage; exit 2; }
    exec ros2 bag play "$2"
    ;;
  replay-compare)
    [[ $# -ge 2 ]] || { usage; exit 2; }
    [[ -t 0 ]] || { echo "replay-compare must run in an interactive Ubuntu terminal." >&2; exit 2; }
    exec ros2 bag play --start-paused "$2"
    ;;
  inspect)
    [[ $# -ge 2 ]] || { usage; exit 2; }
    exec python3 "$project_dir/scripts/inspect_livox_bag.py" "$2"
    ;;
  info)
    [[ $# -ge 2 ]] || { usage; exit 2; }
    exec ros2 bag info "$2"
    ;;
  topics)
    exec ros2 topic list --no-daemon --spin-time 10 -t
    ;;
  *) usage; exit 2 ;;
esac
