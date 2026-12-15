#!/usr/bin/env bash
# Default: ego stationary, three moving obstacles. Optional camera-only ego.
set -euo pipefail
cd "$(dirname "$0")/../.."
export TT02_LIDAR_TRAFFIC=1 TT02_TRACK100M=1
export TT02_TRACK_LIGHTING="${1:-normal}"
case "$TT02_TRACK_LIGHTING" in normal|bright|dark|mixed) ;; *) exit 2;; esac
export TT02_GUI="${TT02_GUI:-1}"
unset TT02_ROS2 TT02_CPU_CI TT02_DIRECT_DIAGNOSTIC
case "${2:-stationary}" in
  stationary)
    export TT02_LIDAR_STATIONARY=1
    mkdir -p gpu_results
    out="$(mktemp -d "$PWD/gpu_results/lidar_traffic_XXXXXXXX")"
    export TT02_PARTITION=tt02-lidar-traffic GZ_PARTITION=tt02-lidar-traffic TT02_TEST_SPEED_KMH=11
    echo "Evidence: $out"
    echo "Scan topic: /lidar/c1/scan (GZ_PARTITION=tt02-lidar-traffic)"
    exec bash camera/tests/run_moving_oval.sh 1 "$out" ;;
  moving)
    unset TT02_LIDAR_STATIONARY
    echo 'SIMULATION ONLY: camera-only ego; lidar scan not yet used for braking.'
    exec bash camera/tests/run_camera_direct.sh "$TT02_TRACK_LIGHTING" ;;
  *) echo 'Use normal|bright|dark|mixed stationary|moving' >&2;exit 2;;
esac
