#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# Fail closed in a ROS-sourced shell instead of silently linking ROS vendor libraries.
if [[ -n "${ROS_DISTRO:-}${AMENT_PREFIX_PATH:-}${COLCON_PREFIX_PATH:-}" ||
      "${PATH:-}:${LD_LIBRARY_PATH:-}:${PYTHONPATH:-}:${CMAKE_PREFIX_PATH:-}" == *"/opt/ros/"* ]]; then
    echo 'Open a clean shell without ROS setup; activate only the CUDA Python environment.' >&2
    exit 2
fi
root="$(cd "$here/../../.." && pwd)"
baseline="$here/baseline"
lighting="${1:-normal}"
case "$lighting" in all) maps=(normal bright dark mixed);; normal|bright|dark|mixed) maps=("$lighting");; *) echo 'Use normal|bright|dark|mixed|all' >&2;exit 2;; esac
# These flags select the recorded Stage73 branch-continuity trial only.
export TT02_ROS2=0 TT02_NATIVE_ONLY=1 TT02_CPU_CI=0 TT02_VARIABLE_BRANCH=1
unset TT02_DIRECT_CPU_CI
export TT02_DIRECT_MERGE_GUARD="${TT02_DIRECT_MERGE_GUARD:-3}"
case "$TT02_DIRECT_MERGE_GUARD" in 0|1|2|3) ;; *) echo 'TT02_DIRECT_MERGE_GUARD must be 0, 1, 2 or 3' >&2;exit 2;; esac
unset TT02_BOUNDARY_CONTROL TT02_CORRIDOR_CONTROL TT02_STAGE75 TT02_STAGE77 TT02_WIDE_RANGE TT02_COMMON_TIMING_GUARD TT02_DIRECT_DIAGNOSTIC
python -c 'import cupy as cp, cv2; assert cp.cuda.runtime.getDeviceCount()>0; print("CUDA device available")'
bash "$here/preflight.sh"
mkdir -p "$root/gpu_results"
export TT02_BATCH_ROOT="$(mktemp -d "$root/gpu_results/direct_60in50out_XXXXXXXX")"
echo "Baseline: f10bc3367cc54956c7f68aee7223b2167fd6b14a (Stage73 branch continuity, 11 km/h), merge guard=$TT02_DIRECT_MERGE_GUARD"
echo "Evidence: $TT02_BATCH_ROOT"
cd "$baseline"
failed=0
for map in "${maps[@]}"; do
    bash camera/tests/run_track100m.sh "$map" two-laps fast || failed=1
done
python "$root/camera/packages/audit.py" "$TT02_BATCH_ROOT" direct "${maps[@]}" || failed=1
exit "$failed"
