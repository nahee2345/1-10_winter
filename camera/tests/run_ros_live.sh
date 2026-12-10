#!/usr/bin/env bash
set -euo pipefail
mkdir -p evidence/ros
out="$(realpath evidence/ros)"
export ROS_DOMAIN_ID=72
export GZ_PARTITION="camera-ros-ci-$$"
export LIBGL_ALWAYS_SOFTWARE=1
pids=()
cleanup(){ for p in "${pids[@]}"; do kill "$p" 2>/dev/null || true; done; wait || true; }
trap cleanup EXIT
python3 camera/tests/ros_live_probe.py "$out" > "$out/probe.log" 2>&1 &
probe=$!;pids+=("$probe")
python3 camera/scripts/camera_fixture_node.py --ros-args -p use_sim_time:=true -p debug_images:=false -p debug_details:=false > "$out/node.log" 2>&1 &
pids+=("$!")
ros2 run ros_gz_bridge parameter_bridge '/camera/sim_ideal@sensor_msgs/msg/Image[gz.msgs.Image' '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' > "$out/bridge.log" 2>&1 &
bridge=$!;pids+=("$bridge")
xvfb-run -a -s '-screen 0 1280x1024x24' gz sim -s -r camera/worlds/camera_fixture.sdf > "$out/gazebo.log" 2>&1 &
pids+=("$!")
for i in $(seq 1 45); do
  test ! -f "$out/ready" || break
  sleep 1
done
# Do not extend the validity deadline or change camera update rate to pass.
if test -f "$out/ready"; then sleep 15; fi
# Stop bridge process group by killing its actual parameter_bridge child first.
pkill -TERM -P "$bridge" || true
kill "$bridge" 2>/dev/null || true
python3 -c 'import json,time,sys;open(sys.argv[1],"w").write(json.dumps({"monotonic":time.monotonic()}))' "$out/stop.json"
rc=0
wait "$probe" || rc=$?
cat "$out/probe.log"
exit "$rc"
