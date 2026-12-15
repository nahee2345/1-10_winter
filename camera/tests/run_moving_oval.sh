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
if [[ "${TT02_NATIVE_ONLY:-0}" != 1 ]]; then
    set +u
    source /opt/ros/jazzy/setup.bash
    set -u
elif [[ "${TT02_ROS2:-0}" == 1 || "${TT02_TEST_SPEED_KMH:-3}" == 3 ]]; then
    echo 'Native-only package requires direct experimental drive (6-15 km/h)' >&2
    exit 2
fi
case "${TT02_TEST_SPEED_KMH:-3}" in
  3)
    cmake -S "$hw/scripts/drive_build" -B "$hw/build/tt02_drive"
    cmake --build "$hw/build/tt02_drive" -j2
    export GZ_SIM_SYSTEM_PLUGIN_PATH="$hw/build/tt02_drive${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
    ;;
  6|8|10|11|15)
    python camera/scripts/prepare_fast_drive.py "$hw" "$out" --speed-kmh "$TT02_TEST_SPEED_KMH"
    cmake -S "$out/experimental_drive" -B "$out/experimental_drive/build"
    cmake --build "$out/experimental_drive/build" -j2
    test -s "$out/experimental_drive/build/libtt02_drive.so"
    ;;
  *) echo 'test speed must be 3, 6, 8, 10 or 11 km/h' >&2;exit 2;;
esac
export GZ_SIM_RESOURCE_PATH="$hw/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export GZ_PARTITION="${TT02_PARTITION:-tt02-camera-moving-oval}"
if [[ "${TT02_CPU_CI:-0}" == 1 ]]; then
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
bash camera/tests/build_live_bridge.sh "$out" "${TT02_TEST_SPEED_KMH:-3}"
if [[ "${TT02_ROS2:-0}" == 1 ]]; then
    world="$(python -c 'import json,sys;print(json.load(open(sys.argv[1]))["world"])' "$out/mount.json")"
    image_args=()
    if [[ "${TT02_ROS_IMAGE_BACKEND:-intra}" != intra ]]; then
        image_args+=('/camera/sim_ideal@sensor_msgs/msg/Image[gz.msgs.Image')
    fi
    ros2 run ros_gz_bridge parameter_bridge "${image_args[@]}" \
      "/world/$world/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock" \
      '/hardware/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' \
      --ros-args -r /camera/sim_ideal:=/camera/image_raw -r "/world/$world/clock:=/clock" >"$out/ros_bridge.log" 2>&1 &
    /usr/bin/python3 camera/scripts/ros_drive_guard.py --speed-kmh "${TT02_TEST_SPEED_KMH:-3}" --log "$out/ros_guard.csv" >"$out/ros_guard.log" 2>&1 &
fi
if [[ "${TT02_GUI:-1}" == 0 ]]; then
    exec gz sim -s -r "$out/moving_oval.sdf"
fi
exec gz sim -r "$out/moving_oval.sdf"
