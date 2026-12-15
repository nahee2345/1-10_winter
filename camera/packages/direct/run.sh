#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# Fail closed in a ROS-sourced shell instead of silently linking ROS vendor libraries.
if [[ -n "${ROS_DISTRO:-}${AMENT_PREFIX_PATH:-}${COLCON_PREFIX_PATH:-}" ||
      "${PATH:-}:${LD_LIBRARY_PATH:-}:${PYTHONPATH:-}:${CMAKE_PREFIX_PATH:-}" == *"/opt/ros/"* ]]; then
    echo 'Open a clean shell without ROS setup; activate only the CUDA Python environment.' >&2
    exit 2
fi
export TT02_ROS2=0 TT02_NATIVE_ONLY=1
exec bash "$here/../run_gpu.sh" direct "${1:-normal}"
