#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
hw="$HOME/tt02_camera_hardware_oval"
lane="${1:-2}"
case "$lane" in 1|2|3) ;; *) echo 'lane must be 1, 2 or 3' >&2;exit 2;; esac
out="${2:-$PWD/gpu_results/moving_oval}"
mkdir -p "$out"
out="$(realpath "$out")"
sha=dd78a690162a3a9d5c4615c1078171af5c755e3e
git fetch origin production/hardware-integration
if [[ ! -e "$hw" ]]; then git worktree add --detach "$hw" "$sha"; fi
test "$(git -C "$hw" rev-parse HEAD)" = "$sha"
if [[ "${TT02_TRACK100M:-0}" == 1 ]]; then
    [[ "$lane" == 1 ]] || { echo 'initial 100m trial requires lane 1' >&2;exit 2; }
    map="$HOME/tt02_camera_track100m_variable_987e6d2"
    map_sha=987e6d248183a027b4b1267a65dcabbfa9ce3a00
    git fetch origin production/track-3lane-100m
    if [[ ! -e "$map" ]]; then git worktree add --detach "$map" "$map_sha"; fi
    test "$(git -C "$map" rev-parse HEAD)" = "$map_sha"
    python camera/scripts/build_moving_track100m.py "$hw" "$map" "$out" --lighting "${TT02_TRACK_LIGHTING:-normal}"
else
    python camera/scripts/build_moving_oval.py "$hw" "$out" --lane "$lane" --straight-m "${TT02_TEST_STRAIGHT_M:-4}" --inner-radius-m "${TT02_TEST_INNER_RADIUS_M:-.55}"
fi
# ROS vendor CMake discovery is for original hardware drive plugin only.
set +u
source /opt/ros/jazzy/setup.bash
set -u
case "${TT02_TEST_SPEED_KMH:-3}" in
  3)
    cmake -S "$hw/scripts/drive_build" -B "$hw/build/tt02_drive"
    cmake --build "$hw/build/tt02_drive" -j2
    export GZ_SIM_SYSTEM_PLUGIN_PATH="$hw/build/tt02_drive${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
    ;;
  6|8|10|11)
    python camera/scripts/prepare_fast_drive.py "$hw" "$out" --speed-kmh "$TT02_TEST_SPEED_KMH"
    cmake -S "$out/experimental_drive" -B "$out/experimental_drive/build"
    cmake --build "$out/experimental_drive/build" -j2
    test -s "$out/experimental_drive/build/libtt02_drive.so"
    ;;
  *) echo 'test speed must be 3, 6, 8, 10 or 11 km/h' >&2;exit 2;;
esac
export GZ_SIM_RESOURCE_PATH="$hw/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export GZ_PARTITION="${TT02_PARTITION:-tt02-camera-moving-oval}"
if [[ "${TT02_LIDAR_TRAFFIC:-0}" == 1 ]]; then
    [[ "${TT02_TRACK100M:-0}" == 1 ]] || { echo 'Traffic requires 100m track' >&2;exit 2; }
    cmake -S camera/tests/traffic_build -B "$out/traffic_build" -DCMAKE_BUILD_TYPE=Release
    cmake --build "$out/traffic_build" --parallel 2
    python camera/scripts/add_lidar_traffic.py "$out" "$out/traffic_build/libtt02_scripted_traffic.so"
fi
gz sdf -k "$out/moving_oval.sdf"
bash camera/tests/build_direct_bridge.sh "$out" "${TT02_TEST_SPEED_KMH:-3}"
if [[ "${TT02_MONITOR:-0}" == 1 && -n "${TT02_MONITOR_READY:-}" ]]; then
    python - "$TT02_MONITOR_READY" "$out" "$GZ_PARTITION" <<'PYMON'
import sys,json,os
from pathlib import Path
p=Path(sys.argv[1]);out=Path(sys.argv[2])
tmp=p.with_suffix(".tmp")
tmp.write_text(json.dumps(dict(receiver=str(out/"direct_bridge_build/lidar_monitor_rx"),partition=sys.argv[3],out=str(out))))
os.replace(tmp,p)
PYMON
fi
if [[ "${TT02_GUI:-1}" == 0 ]]; then
    exec gz sim -s -r "$out/moving_oval.sdf"
fi
exec gz sim -r "$out/moving_oval.sdf"
