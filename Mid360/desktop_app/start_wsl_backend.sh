#!/usr/bin/env bash
set -eo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$project_root/scripts/workspace_paths.sh"
source "$ros_setup"
source "$livox_ws/install/setup.bash"
if [[ "$livo_ws" != "$livox_ws" ]]; then
  source "$livo_ws/install/setup.bash"
fi
set -u
export LD_LIBRARY_PATH="$sdk_prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file://$project_root/config/cyclonedds.xml}"
exec python3 "$project_root/desktop_app/wsl_backend.py" \
  --project-root "$project_root" "$@"
