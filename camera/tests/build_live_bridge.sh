#!/usr/bin/env bash
# Build with the sourced Jazzy vendor environment or native Harmonic CMake targets.
set -euo pipefail
cd "$(dirname "$0")/../.."
out="${1:?output directory required}"
speed="${2:-10}"
case "$speed" in 3|6|8|10|11|15) ;; *) echo 'unsupported bridge speed cap' >&2;exit 2;; esac
mkdir -p "$out"
out="$(realpath "$out")"
rm -f "$out/live_bridge.so" "$out/ros76_image_rx.so"
native=OFF
if [[ "${TT02_ROS2:-0}" == 1 && "${TT02_ROS_IMAGE_BACKEND:-intra}" != python ]]; then native=ON;fi
cmake -S camera/tests/live_bridge_build -B "$out/live_bridge_build" \
    -DCMAKE_BUILD_TYPE=Release -DTT02_TEST_MAX_SPEED_KMH="$speed" -DTT02_ROS2_IMAGE="$native" -DTT02_NATIVE_ONLY="${TT02_NATIVE_ONLY:-0}"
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

if [[ "$native" == ON ]]; then
    test -s "$out/live_bridge_build/ros76_image_rx.so"
    cp "$out/live_bridge_build/ros76_image_rx.so" "$out/ros76_image_rx.so"
    python3 - "$out/ros76_image_rx.so" <<'PY'
import ctypes,sys
lib=ctypes.CDLL(sys.argv[1])
for name in ('ros76_rx_open','ros76_rx_ready','ros76_rx_read','ros76_rx_source_count','ros76_rx_close'):getattr(lib,name)
print('Native ROS image receiver ABI PASS')
PY
fi
