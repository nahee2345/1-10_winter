#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
# Same controller, detector and tracker; only unused diagnostic stages removed.
python camera/tests/test_control_scale.py
failed=0
for lighting in dark mixed; do
    echo "=== Sequential two-lap trial: $lighting / output target 50 FPS ==="
    bash camera/tests/run_track100m.sh "$lighting" two-laps fast || failed=1
done
exit "$failed"
