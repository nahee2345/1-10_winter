#!/usr/bin/env bash
# Empty pinned Gazebo fixture only; does not run the autonomous controller.
set -euo pipefail
cd "$(dirname "$0")/../.."
out="$(realpath -m "${1:-$PWD/evidence/native-startup}")"
mkdir -p "$out"
unset TT02_TRAFFIC_CASE TT02_TRAFFIC_MOVING TT02_TRAFFIC_COUNT TT02_EXPERIMENTAL_OVERTAKE
export TT02_TRACK100M=1 TT02_TRACK_LIGHTING=normal TT02_VEHICLE_PROFILE=c1 TT02_TEST_SPEED_KMH=11 TT02_GUI=0
export GZ_PARTITION="tt02-native-startup-$"
export TT02_PARTITION="$GZ_PARTITION"
setsid xvfb-run -a bash camera/tests/run_moving_oval.sh 1 "$out" >"$out/gazebo.log" 2>&1 &
pid=$!
cleanup(){ kill -TERM -- "-$pid" 2>/dev/null || true; sleep .3; kill -KILL -- "-$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true; }
trap cleanup EXIT
ready=0
for _ in {1..240}; do
    kill -0 "$pid" 2>/dev/null || break
    if [[ -s "$out/live_bridge.so" ]] && timeout 3 gz topic -l 2>/dev/null | grep -Fxq '/camera/sim_ideal'; then
        ready=1;break
    fi
    sleep 1
done
if [[ "$ready" != 1 ]]; then
    echo 'Native startup blocked; camera topic or bridge unavailable';tail -n 100 "$out/gazebo.log"
    printf '%s\n' '{"status":"BLOCKED","reason":"Gazebo camera topic or native bridge not ready"}' >"$out/native_startup_result.json"
    exit 1
fi
timeout 80s python camera/tests/native_startup_probe.py "$out"
