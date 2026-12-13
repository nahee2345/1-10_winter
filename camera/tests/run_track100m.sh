#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
unset TT02_ROS2 TT02_CPU_CI
export TT02_TRACK100M=1
exec bash camera/tests/run_all_lanes.sh 11 15 stage71 1
