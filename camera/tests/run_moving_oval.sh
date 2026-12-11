#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
hw="$HOME/tt02_camera_hardware_oval"
out="$PWD/gpu_results/moving_oval"
sha=dd78a690162a3a9d5c4615c1078171af5c755e3e
git fetch origin production/hardware-integration
if [[ ! -e "$hw" ]]; then git worktree add --detach "$hw" "$sha"; fi
test "$(git -C "$hw" rev-parse HEAD)" = "$sha"
python camera/scripts/build_moving_oval.py "$hw" "$out"
# ROS vendor CMake discovery is for original hardware drive plugin only.
set +u
source /opt/ros/jazzy/setup.bash
set -u
cmake -S "$hw/scripts/drive_build" -B "$hw/build/tt02_drive"
cmake --build "$hw/build/tt02_drive" -j2
export GZ_SIM_SYSTEM_PLUGIN_PATH="$hw/build/tt02_drive${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_SIM_RESOURCE_PATH="$hw/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export GZ_PARTITION=tt02-camera-moving-oval
gz sdf -k "$out/moving_oval.sdf"
g++ -std=c++17 -O2 -shared -fPIC camera/tests/live_camera_bridge.cc -o "$out/live_bridge.so" $(pkg-config --cflags --libs gz-transport13 gz-msgs10) -pthread
exec gz sim -r "$out/moving_oval.sdf"
