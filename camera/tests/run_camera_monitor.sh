#!/usr/bin/env bash
# Independent, per-workspace monitor. It survives every simulation run.
set -euo pipefail
cd "$(dirname "$0")/../.."
tag="$(printf '%s' "$PWD" | sha256sum | cut -c1-12)"
dir="/dev/shm/tt02-camera-monitor-$(id -u)-$tag"
umask 077
mkdir -p "$dir"
[[ -O "$dir" && ! -L "$dir" ]] || { echo 'Unsafe monitor directory' >&2; exit 1; }
chmod 700 "$dir"
frames="$dir/frames"
url="http://127.0.0.1:8765"
exec 8>"$dir/server.lock"
flock 8
health(){
    python - "$frames" <<'PY'
import json,sys,urllib.request
try:
    with urllib.request.urlopen('http://127.0.0.1:8765/health',timeout=.4) as r:
        data=json.load(r)
    sys.exit(0 if data.get('frame_file')==sys.argv[1] else 2)
except Exception:sys.exit(1)
PY
}
ensure(){
    local rc=0 pid ready=0
    health || rc=$?
    if [[ "$rc" == 0 ]]; then
        echo "Web monitor already running: $url" >&2
        printf '%s\n' "$frames"
        return
    fi
    if [[ "$rc" == 2 ]]; then
        echo "Port 8765 is occupied by another monitor; stop it before starting this workspace." >&2
        return 1
    fi
    truncate -s 16777216 "$frames"
    # Clear the previous frame without replacing the mmap inode.
    printf '\0\0\0\0\0\0\0\0' | dd of="$frames" bs=8 count=1 conv=notrunc status=none
    nohup setsid python camera/tests/camera_monitor.py "$frames" --active-file "$dir/active" --fps "${TT02_MONITOR_FPS:-30}"         </dev/null >"$dir/server.log" 2>&1 8>&- &
    pid=$!
    printf '%s\n' "$pid" > "$dir/server.pid"
    for _ in {1..50}; do
        if health; then ready=1; break; fi
        kill -0 "$pid" 2>/dev/null || break
        sleep .1
    done
    if [[ "$ready" != 1 ]]; then
        echo "Monitor startup failed: $dir/server.log" >&2
        tail -n 10 "$dir/server.log" >&2 || true
        return 1
    fi
    echo "Web monitor started: $url" >&2
    if [[ "${TT02_MONITOR_OPEN:-1}" == 1 ]] && command -v xdg-open >/dev/null && [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
        nohup xdg-open "$url" </dev/null >/dev/null 2>&1 8>&- &
    fi
    printf '%s\n' "$frames"
}
case "${1:-start}" in
    ensure) ensure ;;
    start) ensure >/dev/null ;;
    status) if health; then echo "Running: $url"; else echo "Not running"; exit 1; fi ;;
    stop)
        if health; then
            pid=$(cat "$dir/server.pid")
            [[ "$pid" =~ ^[0-9]+$ ]] && [[ -r "/proc/$pid/cmdline" ]] &&
                tr '\0' '\n' <"/proc/$pid/cmdline" | grep -Fxq -- "$frames" ||
                { echo 'Monitor PID could not be verified' >&2; exit 1; }
            kill -TERM "$pid"
            for _ in {1..30}; do
                if ! health; then break; fi
                sleep .1
            done
            if health; then echo 'Monitor did not stop' >&2; exit 1; fi
            echo 'Web monitor stopped'
        else echo 'Web monitor is not running'; fi ;;
    *) # Compatibility: monitor + requested drive mode.
        flock -u 8; exec 8>&-
        exec bash camera/tests/run_camera_direct.sh "$@" ;;
esac
