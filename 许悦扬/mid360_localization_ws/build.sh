#!/usr/bin/env bash
set -e

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
source /opt/ros/humble/setup.bash
source "$workspace/sdk_env.sh"
cd "$workspace"
mkdir -p src/fast_lio/Log

colcon build --symlink-install --parallel-workers "${MID360_BUILD_JOBS:-2}" --cmake-args \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DROS_EDITION=ROS2 -DDISTRO_ROS=humble \
  "-DLIVOX_SDK2_ROOT=$livox_sdk_root"
