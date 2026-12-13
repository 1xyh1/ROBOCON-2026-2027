#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$root/env.sh"
exec python3 -B "$root/scripts/launch_slam.py" "$@"
