#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
tmp="$(mktemp -d /dev/shm/tt02-camera-monitor.XXXXXXXX)"
export TT02_CAMERA_MONITOR_FILE="$tmp/frames"
truncate -s 16777216 "$TT02_CAMERA_MONITOR_FILE"
python camera/tests/camera_monitor.py "$TT02_CAMERA_MONITOR_FILE" --fps "${TT02_MONITOR_FPS:-60}" &
pid=$!
cleanup(){ kill -TERM "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true; rm -rf "$tmp"; }
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
echo 'Open http://127.0.0.1:8765'
bash camera/tests/run_camera_direct.sh "${1:-normal}"
