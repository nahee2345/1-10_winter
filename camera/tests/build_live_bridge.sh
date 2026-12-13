#!/usr/bin/env bash
# Build with the sourced Jazzy vendor environment or native Harmonic CMake targets.
set -euo pipefail
cd "$(dirname "$0")/../.."
out="${1:?output directory required}"
speed="${2:-10}"
case "$speed" in 3|6|8|10|11|15) ;; *) echo 'unsupported bridge speed cap' >&2;exit 2;; esac
mkdir -p "$out"
out="$(realpath "$out")"
rm -f "$out/live_bridge.so"
cmake -S camera/tests/live_bridge_build -B "$out/live_bridge_build" \
    -DCMAKE_BUILD_TYPE=Release -DTT02_TEST_MAX_SPEED_KMH="$speed"
cmake --build "$out/live_bridge_build" --parallel 2
test -s "$out/live_bridge_build/live_bridge.so"
# Check dynamic dependencies and every required exported entry point before launch.
python3 - "$out/live_bridge_build/live_bridge.so" <<'PY'
import ctypes,sys
lib=ctypes.CDLL(sys.argv[1])
for name in ('bridge_open','bridge_open_pose_only','bridge_read','bridge_command','bridge_trial_pose','bridge_close'):
    getattr(lib,name)
print('Live bridge dynamic loading and C ABI symbols PASS')
PY
cp "$out/live_bridge_build/live_bridge.so" "$out/live_bridge.so.tmp"
mv "$out/live_bridge.so.tmp" "$out/live_bridge.so"
