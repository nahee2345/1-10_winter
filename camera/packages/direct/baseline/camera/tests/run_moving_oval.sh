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
# Standalone Harmonic only. The restored direct profile always uses 11 km/h.
if [[ "${TT02_TEST_SPEED_KMH:-3}" == 3 ]]; then
    echo 'Restored native package requires the isolated experimental drive build' >&2
    exit 2
fi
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
if [[ "${TT02_DIRECT_CPU_CI:-0}" == 1 ]]; then
    python - "$out/moving_oval.sdf" <<'PY'
import sys,xml.etree.ElementTree as E
p=sys.argv[1];t=E.parse(p);physics=t.find("world/physics")
if physics is None:raise RuntimeError("missing physics")
e=physics.find("real_time_factor")
if e is None:e=E.SubElement(physics,"real_time_factor")
e.text="0.35";t.write(p,encoding="utf-8",xml_declaration=True)
PY
fi
gz sdf -k "$out/moving_oval.sdf"
cmake -S camera/tests/native_bridge_build -B "$out/native_bridge_build" \
    -DCMAKE_BUILD_TYPE=Release -DTT02_TEST_MAX_SPEED_KMH="$TT02_TEST_SPEED_KMH"
cmake --build "$out/native_bridge_build" --parallel 2
python - "$out/native_bridge_build/live_bridge.so" <<'PY'
import ctypes,sys
lib=ctypes.CDLL(sys.argv[1])
for symbol in ('bridge_open','bridge_read','bridge_command','bridge_trial_pose','bridge_close'):
    getattr(lib,symbol)
print('Standalone Gazebo bridge ABI PASS')
PY
cp "$out/native_bridge_build/live_bridge.so" "$out/live_bridge.so.tmp"
mv "$out/live_bridge.so.tmp" "$out/live_bridge.so"
if [[ "${TT02_GUI:-1}" == 0 ]]; then
    exec gz sim -s -r "$out/moving_oval.sdf"
fi
exec gz sim -r "$out/moving_oval.sdf"
