#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
set +u
source /opt/ros/jazzy/setup.bash
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export TT02_ROS2=1 TT02_VARIABLE_BRANCH=1 TT02_BOUNDARY_CONTROL=1 TT02_CORRIDOR_CONTROL=1 TT02_STAGE75=1
export TT02_STAGE77="${TT02_STAGE77:-0}"
export TT02_ROS_IMAGE_BACKEND="${TT02_ROS_IMAGE_BACKEND:-intra}"
python -c 'import rclpy, sensor_msgs.msg, diagnostic_msgs.msg, nav_msgs.msg, visualization_msgs.msg; print("ROS imports OK")'
python camera/tests/test_ros_image_codec.py --ros
python camera/tests/test_command_pair.py
python camera/tests/test_ros76_cap.py
python camera/tests/test_ros76_debug_serialization.py
python camera/tests/test_ros76_safety.py
python camera/tests/test_stage77_curve.py
if [[ "${1:-normal}" == all ]]; then
    exec bash camera/tests/run_variable_four_maps.sh
fi
exec bash camera/tests/run_track100m.sh "${1:-normal}" two-laps fast
