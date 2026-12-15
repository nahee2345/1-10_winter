#!/usr/bin/env bash
set -euo pipefail
mkdir -p "$1"
out="$(realpath "$1")"
world="$(realpath "$2")"
shift 2
export GZ_PARTITION="camera-ci-$(basename "$out")-$$"
export LIBGL_ALWAYS_SOFTWARE=1
gz sdf -k "$world" > "$out/sdf.log" 2>&1
timeout 115s xvfb-run -a -s '-screen 0 1280x1024x24' gz sim -s -r "$world" > "$out/gazebo.log" 2>&1 &
sim=$!
trap 'kill "$sim" 2>/dev/null || true; wait "$sim" 2>/dev/null || true' EXIT
./capture_camera "$out" > "$out/capture.log" 2>&1
kill "$sim" 2>/dev/null || true
wait "$sim" 2>/dev/null || true
trap - EXIT
python3 camera/scripts/replay_gazebo_frames.py "$out" "$@" | tee "$out/replay.log"
