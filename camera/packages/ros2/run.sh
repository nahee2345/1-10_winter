#!/usr/bin/env bash
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
set -u
export TT02_ROS2=1 TT02_NATIVE_ONLY=0
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
# Actual ROS image topic through ros_gz_bridge, not the intra-process shortcut.
export TT02_ROS_IMAGE_BACKEND=native
python -c 'import rclpy, sensor_msgs.msg, diagnostic_msgs.msg, nav_msgs.msg, visualization_msgs.msg'
exec bash "$here/../run_gpu.sh" ros2 "${1:-normal}"
