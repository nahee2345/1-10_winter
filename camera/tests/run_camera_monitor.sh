#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
tmp="$(mktemp -d /dev/shm/tt02-camera-monitor.XXXXXXXX)"
export TT02_CAMERA_MONITOR_FILE="$tmp/frames"
export TT02_DIRECT_REFINE=12
# Preserve R12 default C1 follow guard; an explicit camera-only diagnostic may set TT02_LIDAR_CONTROL=0.
truncate -s 16777216 "$TT02_CAMERA_MONITOR_FILE"
port="${TT02_MONITOR_PORT:-8765}"
instance="$(basename "$tmp")"
python camera/tests/camera_monitor.py "$TT02_CAMERA_MONITOR_FILE" --fps "${TT02_MONITOR_FPS:-60}" --port "$port" --instance "$instance" &
pid=$!
cleanup(){ kill -TERM "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true; rm -rf "$tmp"; }
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
ready=0
for _ in {1..50}; do
    kill -0 "$pid" 2>/dev/null || break
    if python - "$port" "$instance" <<'PY' 2>/dev/null
import json,sys,urllib.request
with urllib.request.urlopen(f"http://127.0.0.1:{sys.argv[1]}/health",timeout=.3) as r:
    h=json.load(r)
assert h["worker_ready"] and h["worker_error"] is None and h["instance"]==sys.argv[2]
PY
    then
        ready=1; break
    fi
    sleep .1
done
[[ "$ready" == 1 ]] && kill -0 "$pid" 2>/dev/null || { echo 'Monitor startup failed: check port 8765 and Python errors' >&2; exit 1; }
echo "Web reader ready: http://127.0.0.1:$port (awaiting live camera frames)"
if [[ "${TT02_MONITOR_OPEN:-1}" == 1 ]] && command -v xdg-open >/dev/null; then
    xdg-open "http://127.0.0.1:$port" >/dev/null 2>&1 &
fi
bash camera/tests/run_camera_direct.sh "${1:-normal}" "${2:-normal}"
