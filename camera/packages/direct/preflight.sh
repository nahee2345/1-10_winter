#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/baseline"
for f in camera/tests/{run_moving_oval,run_all_lanes,run_track100m}.sh; do bash -n "$f"; done
python -m py_compile camera/tests/drive_moving_oval.py camera/scripts/prepare_fast_drive.py camera/scripts/transport_fps.py
python camera/tests/test_control_scale.py
python camera/tests/test_variable_branch_control.py
python camera/tests/test_direct_merge_guard.py
PYTHONPATH="$PWD/camera/scripts${PYTHONPATH:+:$PYTHONPATH}" python camera/tests/test_direct_merge_guard_v2.py
PYTHONPATH="$PWD/camera/scripts${PYTHONPATH:+:$PYTHONPATH}" python camera/tests/test_direct_merge_guard_v3.py
python camera/tests/test_merge_seed.py
