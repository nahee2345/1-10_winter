#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
mode="${1:?direct or ros2}"
lighting="${2:-normal}"
case "$mode:${TT02_ROS2:-}" in direct:0|ros2:1) ;; *) exit 2;; esac
case "$lighting" in all) maps=(normal bright dark mixed);; normal|bright|dark|mixed) maps=("$lighting");; *) echo 'Use normal|bright|dark|mixed|all' >&2;exit 2;; esac
export TT02_CPU_CI=0 TT02_DIRECT_DIAGNOSTIC=0 TT02_COMMON_TIMING_GUARD=1
export TT02_VARIABLE_BRANCH=1 TT02_BOUNDARY_CONTROL=1 TT02_CORRIDOR_CONTROL=1 TT02_STAGE75=1 TT02_STAGE77=0 TT02_WIDE_RANGE=6.0
python -c 'import cupy as cp, cv2; assert cp.cuda.runtime.getDeviceCount()>0; print("CUDA device available")'
mkdir -p gpu_results
export TT02_BATCH_ROOT="$(mktemp -d "$PWD/gpu_results/${mode}_60in50out_XXXXXXXX")"
echo "Evidence: $TT02_BATCH_ROOT"
failed=0
for map in "${maps[@]}"; do
    bash camera/tests/run_track100m.sh "$map" two-laps fast || failed=1
done
python camera/packages/audit.py "$TT02_BATCH_ROOT" "$mode" "${maps[@]}" || failed=1
exit "$failed"
