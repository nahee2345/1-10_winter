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
python camera/scripts/build_moving_oval.py "$hw" "$out" --lane "$lane" --straight-m "${TT02_TEST_STRAIGHT_M:-4}" --inner-radius-m "${TT02_TEST_INNER_RADIUS_M:-.55}"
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
if [[ "${TT02_ROS2:-0}" == 1 && "${TT02_CPU_CI:-0}" == 1 ]]; then
    # Only CI rendering pacing; no changes to time-step, vehicle or track geometry.
    python3 - "$out/moving_oval.sdf" <<'PY'
import sys,xml.etree.ElementTree as E
p=sys.argv[1];t=E.parse(p);physics=t.find('world/physics')
if physics is None:raise RuntimeError('missing physics')
e=physics.find('real_time_factor')
if e is None:e=E.SubElement(physics,'real_time_factor')
e.text='0.15';t.write(p,encoding='utf-8',xml_declaration=True)
PY
fi
gz sdf -k "$out/moving_oval.sdf"
g++ -std=c++17 -O2 -shared -fPIC -DTT02_TEST_MAX_SPEED_KMH="${TT02_TEST_SPEED_KMH:-3}" camera/tests/live_camera_bridge.cc -o "$out/live_bridge.so" $(pkg-config --cflags --libs gz-transport13 gz-msgs10) -pthread
if [[ "${TT02_ROS2:-0}" == 1 ]]; then
    ros2 run ros_gz_bridge parameter_bridge \
      '/camera/sim_ideal@sensor_msgs/msg/Image[gz.msgs.Image' \
      '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
      '/hardware/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' \
      --ros-args -r /camera/sim_ideal:=/camera/image_raw >"$out/ros_bridge.log" 2>&1 &
    python3 camera/scripts/ros_drive_guard.py --log "$out/ros_guard.csv" >"$out/ros_guard.log" 2>&1 &
fi
if [[ "${TT02_GUI:-1}" == 0 ]]; then
    exec gz sim -s -r "$out/moving_oval.sdf"
fi
exec gz sim -r "$out/moving_oval.sdf"
