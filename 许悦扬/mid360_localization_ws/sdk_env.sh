#!/usr/bin/env bash

livox_sdk_root="${LIVOX_SDK2_ROOT:-$workspace/vendor/livox-sdk2}"
if [[ -z "${LIVOX_SDK2_ROOT:-}" && "$(uname -m)" != x86_64 ]]; then
  echo "Set LIVOX_SDK2_ROOT to a Livox SDK2 install for this CPU." >&2
  return 1
fi
if [[ ! -f "$livox_sdk_root/lib/liblivox_lidar_sdk_shared.so" ||
      ! -f "$livox_sdk_root/include/livox_lidar_api.h" ]]; then
  echo "Livox SDK2 library or headers missing under $livox_sdk_root." >&2
  return 1
fi
livox_sdk_root="$(cd "$livox_sdk_root" && pwd -P)"
export LD_LIBRARY_PATH="$livox_sdk_root/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
