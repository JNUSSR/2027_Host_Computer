#!/usr/bin/env bash
set -eo pipefail
mkdir -p /data/bags /data/maps /data/logs
for algorithm in fast_lio fast_lio_weighted fast_livo2 fast_livo2_manual_map fast_livo2_manual_weighted; do
  mkdir -p "/data/algorithms/$algorithm/PCD" "/data/algorithms/$algorithm/Log"
done
for algorithm in fast_livo2 fast_livo2_manual_map fast_livo2_manual_weighted; do
  mkdir -p "/data/algorithms/$algorithm/Log/"{pcd,image,result,ref_cur_combine,Colmap/images,Colmap/sparse/0}
done
export LD_LIBRARY_PATH="${MID360_SDK_PREFIX}/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
source "$MID360_ROS_SETUP"
source "$MID360_WORKSPACE/install/setup.bash"
cd /opt/mid360
if [[ $# -eq 0 ]]; then
  set -- live --algorithm fast_livo2
fi
case "$1" in
  driver|run|fastlio|live|localize|record-raw|record-odom|play|replay-compare|inspect|info|topics|help|-h|--help)
    exec bash scripts/mid360_ros.sh "$@"
    ;;
  *) exec "$@" ;;
esac
