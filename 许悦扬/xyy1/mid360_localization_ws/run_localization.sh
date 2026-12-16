#!/usr/bin/env bash
set -e

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
source /opt/ros/humble/setup.bash
source "$workspace/sdk_env.sh"
if [[ ! -f "$workspace/install/local_setup.bash" ]]; then
  echo "Build the localization workspace first with bash $workspace/build.sh." >&2
  exit 1
fi
source "$workspace/install/local_setup.bash"
exec ros2 launch robocon_localization localization.launch.py "$@"
