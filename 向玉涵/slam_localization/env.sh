#!/usr/bin/env bash
# Source from a terminal to use the unified Ubuntu ROS 2 workspace.
robocon_workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
source /opt/ros/humble/setup.bash
robocon_runtime="$robocon_workspace/resources/runtime"
robocon_ros="$robocon_runtime/rviz/opt/ros/humble"
export AMENT_PREFIX_PATH="$robocon_ros:${AMENT_PREFIX_PATH:-}"
export CMAKE_PREFIX_PATH="$robocon_ros:$robocon_runtime/livox-sdk2:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$robocon_ros/lib:$robocon_ros/lib/x86_64-linux-gnu:$robocon_ros/opt/rviz_ogre_vendor/lib:$robocon_runtime/rviz/usr/lib/x86_64-linux-gnu:$robocon_runtime/livox-sdk2/lib:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="$robocon_runtime/python-ros/lib/python3.10/site-packages:$robocon_ros/local/lib/python3.10/dist-packages:${PYTHONPATH:-}"
export PATH="$robocon_ros/bin:$PATH"
export PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_HOME="$robocon_workspace/resources/state/ros"
export ROS_LOG_DIR="$robocon_workspace/log/runtime"
export XDG_CACHE_HOME="$robocon_workspace/resources/cache"
export TMPDIR="$robocon_workspace/resources/tmp"
export ROBOCON_STATE_DIR="$robocon_workspace/resources/state/runtime"
mkdir -p "$ROS_HOME" "$ROS_LOG_DIR" "$XDG_CACHE_HOME" "$TMPDIR" "$ROBOCON_STATE_DIR"
if [[ -f "$robocon_workspace/install/local_setup.bash" ]]; then
    source "$robocon_workspace/install/local_setup.bash"
fi
