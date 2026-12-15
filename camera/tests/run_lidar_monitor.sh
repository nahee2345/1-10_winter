#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
export TT02_MONITOR=1
tmp="$(mktemp -d)"
export TT02_MONITOR_READY="$tmp/ready.json"
# Vendor libraries for the optional native scan subscriber only.
set +u
source /opt/ros/jazzy/setup.bash
set -u
python camera/tests/drive_monitor.py "$TT02_MONITOR_READY" &
monitor=$!
cleanup(){ kill -INT "$monitor" 2>/dev/null || true; kill -TERM "$monitor" 2>/dev/null || true; wait "$monitor" 2>/dev/null || true; rm -rf "$tmp"; }
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
echo 'Open browser: http://127.0.0.1:8765'
bash camera/tests/run_lidar_traffic.sh "${1:-normal}" "${2:-moving}"
