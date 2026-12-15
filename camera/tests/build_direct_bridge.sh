#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
out="${1:?output directory required}"
speed="${2:-11}"
case "$speed" in 3|6|8|10|11) ;; *) exit 2;; esac
mkdir -p "$out"
out="$(realpath "$out")"
rm -f "$out/live_bridge.so"
cmake -S camera/tests/direct_bridge_build -B "$out/direct_bridge_build" -DCMAKE_BUILD_TYPE=Release -DTT02_TEST_MAX_SPEED_KMH="$speed" -DTT02_MONITOR="${TT02_MONITOR:-OFF}"
cmake --build "$out/direct_bridge_build" --parallel 2
python3 - "$out/direct_bridge_build/live_bridge.so" <<'PY'
import ctypes,sys
lib=ctypes.CDLL(sys.argv[1])
for name in ('bridge_open','bridge_read','bridge_command','bridge_trial_pose','bridge_close'):
    getattr(lib,name)
print('Gazebo direct bridge ABI PASS')
PY
cp "$out/direct_bridge_build/live_bridge.so" "$out/live_bridge.so.tmp"
mv "$out/live_bridge.so.tmp" "$out/live_bridge.so"
