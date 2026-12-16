#!/usr/bin/env bash
set -eo pipefail

source "$(dirname -- "${BASH_SOURCE[0]}")/workspace_paths.sh"

source "$ros_setup"
mkdir -p "$workspace/src" "$workspace/deps"
cp "$project_dir/drivers/livox_ros_driver2/package_ROS2.xml" \
  "$project_dir/drivers/livox_ros_driver2/package.xml"
mkdir -p "$project_dir/../.workspaces"
touch "$project_dir/../.workspaces/COLCON_IGNORE"
sources=(
  "fast_lio:algorithms/fast_lio"
  "fast_lio_weighted:algorithms/fast_lio_weighted"
  "fast_livo2:algorithms/fast_livo2"
  "fast_livo2_manual_map:algorithms/fast_livo2_manual_map"
  "fast_livo2_manual_weighted:algorithms/fast_livo2_manual_weighted"
  "fast_livo2_map_localizer:algorithms/fast_livo2_map_localizer"
  "livox_ros_driver2:drivers/livox_ros_driver2"
  "rpg_vikit_rational_polynomial:third_party/rpg_vikit_rational_polynomial"
  "mid360_live:integration/mid360_live"
)
for entry in "${sources[@]}"; do
  package="${entry%%:*}"
  destination="$workspace/src/$package"
  source_dir="$project_dir/${entry#*:}"
  if [[ -e "$destination" || -L "$destination" ]]; then
    if [[ "$(readlink -f "$destination")" != "$(readlink -f "$source_dir")" ]]; then
      echo "工作空间中已有不同的 $destination，请选择新的 MID360_WORKSPACE。" >&2
      exit 1
    fi
  else
    ln -s "$source_dir" "$destination"
  fi
done

for package in fast_lio fast_lio_weighted; do
  mkdir -p "$project_dir/algorithms/$package/Log" "$project_dir/algorithms/$package/PCD"
done
for package in fast_livo2 fast_livo2_manual_map fast_livo2_manual_weighted; do
  mkdir -p "$project_dir/algorithms/$package/Log/"{pcd,image,result,Colmap/images,Colmap/sparse/0}
done

cmake -S "$project_dir/third_party/livox_sdk2" -B "$workspace/deps/sdk-build" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$sdk_prefix"
cmake --build "$workspace/deps/sdk-build" --parallel "${MID360_BUILD_JOBS:-2}"
cmake --install "$workspace/deps/sdk-build"
export LD_LIBRARY_PATH="$sdk_prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export MAKEFLAGS="-j${MID360_BUILD_JOBS:-2}"
export CMAKE_BUILD_PARALLEL_LEVEL="${MID360_BUILD_JOBS:-2}"
cd "$workspace"
colcon build --base-paths "$workspace/src" --executor sequential \
  --packages-up-to fast_lio fast_lio_weighted fast_livo2 fast_livo2_manual_map fast_livo2_manual_weighted fast_livo2_map_localizer mid360_live \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 -DDISTRO_ROS=humble \
  "-DLIVOX_LIDAR_SDK_LIBRARY=$sdk_prefix/lib/liblivox_lidar_sdk_shared.so" \
  "-DLIVOX_LIDAR_SDK_INCLUDE_DIR=$sdk_prefix/include" \
  "-Dvikit_common_DIR=$workspace/build/vikit_common" \
  "-DMID360_PORTABLE_BUILD=${MID360_PORTABLE_BUILD:-OFF}"
