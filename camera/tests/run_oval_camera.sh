#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
station="${1:-straight}"
case "$station" in straight|corner_entry|corner) ;; *) echo 'unknown station' >&2;exit 2;; esac
hw="$HOME/tt02_camera_hardware_oval"
out="$PWD/gpu_results/vehicle_oval_$station"
sha=dd78a690162a3a9d5c4615c1078171af5c755e3e
git fetch origin production/hardware-integration
if [[ ! -e "$hw" ]]; then git worktree add --detach "$hw" "$sha"; fi
test "$(git -C "$hw" rev-parse HEAD)" = "$sha"
python camera/scripts/build_oval_camera_fixture.py "$hw" "$out" --station "$station"
export GZ_SIM_RESOURCE_PATH="$hw/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sdf -k "$out/vehicle_camera.sdf"
g++ -std=c++17 -O2 camera/tests/capture_vehicle_camera.cc -o "$out/capture_vehicle_camera" $(pkg-config --cflags --libs gz-transport13 gz-msgs10) -pthread
# Isolate from any previous straight fixture or hardware server.
export GZ_PARTITION="tt02-camera-oval-$station"
exec gz sim -r "$out/vehicle_camera.sdf"
