#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
hw="${1:-$HOME/tt02_camera_hardware}"
out="${2:-$PWD/gpu_results/vehicle_camera_mount}"
height="${3:-0.30}"
pitch="${4:-39}"
sha=3a922d8a6eb987205fc04323eb80fa0c35c39833
git fetch origin production/hardware-integration
if [[ ! -e "$hw" ]]; then git worktree add --detach "$hw" "$sha"; fi
test "$(git -C "$hw" rev-parse HEAD)" = "$sha"
python camera/scripts/build_vehicle_camera_fixture.py "$hw" "$out" --height "$height" --pitch "$pitch"
gz sdf -k "$out/vehicle_camera.sdf"
g++ -std=c++17 -O2 camera/tests/capture_vehicle_camera.cc -o "$out/capture_vehicle_camera" $(pkg-config --cflags --libs gz-transport13 gz-msgs10) -pthread
echo "Mount and capture executable prepared: $out"
