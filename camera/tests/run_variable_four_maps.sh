#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p "$PWD/gpu_results"
export TT02_BATCH_ROOT="$(mktemp -d "$PWD/gpu_results/variable_four_maps_XXXXXXXX")"
python camera/tests/test_control_scale.py
python camera/tests/test_variable_branch_control.py
python camera/tests/test_yellow_envelope_control.py
export TT02_VARIABLE_BRANCH=1
export TT02_BOUNDARY_CONTROL=1
python camera/tests/test_corridor_control.py
python camera/tests/test_stage75_geometry.py
export TT02_CORRIDOR_CONTROL=1
export TT02_STAGE75=1
failed=0
for lighting in normal bright dark mixed; do
    echo "=== Variable 100m / $lighting / 2 laps / 50 FPS goal ==="
    bash camera/tests/run_track100m.sh "$lighting" two-laps fast || failed=1
done
python camera/tests/summarize_variable_four.py "$TT02_BATCH_ROOT"
exit "$failed"
