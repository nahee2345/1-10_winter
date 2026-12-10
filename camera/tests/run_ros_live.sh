#!/usr/bin/env bash
set -euo pipefail
mkdir -p evidence/ros
out="$(realpath evidence/ros)"
export ROS_DOMAIN_ID=72
export GZ_PARTITION="camera-ros-ci-$$"
export LIBGL_ALWAYS_SOFTWARE=1
# Limit oversubscription from software renderer and numerical libraries.
export LP_NUM_THREADS=2
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
pids=()
cleanup(){
  rc=$?
  trap - EXIT
  for p in "${pids[@]}"; do kill -- "-$p" 2>/dev/null || true; done
  wait || true
  for name in node bridge clock_bridge gazebo probe; do
    if test -f "$out/$name.log"; then
      echo "=== $name.log (last 60 lines) ==="
      tail -n 60 "$out/$name.log"
    fi
  done
  exit "$rc"
}
trap cleanup EXIT
bridge_bin="$(ros2 pkg prefix ros_gz_bridge)/lib/ros_gz_bridge/parameter_bridge"
test -x "$bridge_bin"
setsid python3 camera/tests/ros_live_probe.py "$out" > "$out/probe.log" 2>&1 &
probe=$!;pids+=("$probe")
setsid python3 camera/scripts/camera_fixture_node.py --ros-args -p use_sim_time:=true -p debug_images:=false -p debug_details:=false -p parallel_scales:=${CAMERA_PARALLEL_SCALES:-false} > "$out/node.log" 2>&1 &
node=$!;pids+=("$node")
# Separate image and clock bridges so image loss is tested with a running clock.
case "${CAMERA_BRIDGE_MODE:-generic}" in
  generic)
    setsid "$bridge_bin" '/camera/sim_ideal@sensor_msgs/msg/Image[gz.msgs.Image' > "$out/bridge.log" 2>&1 &
    ;;
  sensor_data)
    image_bin="$(ros2 pkg prefix ros_gz_image)/lib/ros_gz_image/image_bridge"
    test -x "$image_bin"
    setsid "$image_bin" /camera/sim_ideal --ros-args -p qos:=sensor_data > "$out/bridge.log" 2>&1 &
    ;;
  *) echo "unknown bridge mode" >&2; exit 2;;
esac
bridge=$!;pids+=("$bridge")
printf '%s\n' "${CAMERA_BRIDGE_MODE:-generic}" > "$out/bridge_mode.txt"
setsid "$bridge_bin" '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' > "$out/clock_bridge.log" 2>&1 &
clock_bridge=$!;pids+=("$clock_bridge")
setsid xvfb-run -a -s '-screen 0 1280x1024x24' gz sim -s -r camera/worlds/camera_fixture.sdf > "$out/gazebo.log" 2>&1 &
sim=$!;pids+=("$sim")
for i in $(seq 1 45); do
  for p in "$probe" "$node" "$bridge" "$clock_bridge" "$sim"; do
    if ! kill -0 "$p" 2>/dev/null; then echo "Process $p terminated before capture" >&2; exit 1; fi
  done
  test ! -f "$out/ready" || break
  sleep 1
done
if test -f "$out/ready"; then sleep 15; fi
for p in "$node" "$bridge" "$clock_bridge" "$sim"; do
  kill -0 "$p" 2>/dev/null || { echo "Process $p terminated before injection" >&2; exit 1; }
done
python3 -c 'import json,time,sys;open(sys.argv[1],"w").write(json.dumps({"monotonic":time.monotonic()}))' "$out/stop.json"
kill -- "-$bridge"
wait "$bridge" || true
rc=0
wait "$probe" || rc=$?
kill -0 "$clock_bridge" 2>/dev/null || rc=1
kill -0 "$sim" 2>/dev/null || rc=1
exit "$rc"
