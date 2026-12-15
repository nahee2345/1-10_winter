#!/usr/bin/env bash
set -euo pipefail
[[ "${GITHUB_ACTIONS:-}" == true ]] || { echo 'CPU milestone is GitHub Actions only' >&2;exit 2; }
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/../../.." && pwd)"
test "$(git -C "$root" rev-parse HEAD)" = "$GITHUB_SHA"
export TT02_DIRECT_CPU_CI=1 TT02_GUI=0 TT02_VARIABLE_BRANCH=1 TT02_DIRECT_MERGE_GUARD=3 TT02_NATIVE_ONLY=1 TT02_ROS2=0
export TT02_BATCH_ROOT="$root/gpu_results/direct_cpu_one_lap"
mkdir -p "$TT02_BATCH_ROOT"
bash "$here/preflight.sh"
cd "$here/baseline"
set +e
xvfb-run -a bash camera/tests/run_track100m.sh normal two-laps fast 2>&1 | tee "$TT02_BATCH_ROOT/ci-console.log"
rc=${PIPESTATUS[0]}
set -e
python "$here/check_cpu_lap.py" "$TT02_BATCH_ROOT" "$GITHUB_SHA"
exit "$rc"
