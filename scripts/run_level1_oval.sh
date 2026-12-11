#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
ROOT="$PWD"
variant="${1:-fixed}"
case "$variant" in
  fixed|native) ;;
  wishbone) echo 'WARNING: experimental closed-loop suspension, not validated. Do not treat this as a completed hardware model.' >&2 ;;
  *) echo "Usage: bash scripts/run_level1_oval.sh [fixed|native|wishbone]" >&2; exit 2 ;;
esac
source /opt/ros/jazzy/setup.bash
python3 scripts/generate_integrated_model.py
if [[ "$variant" != native ]]; then
  python3 scripts/generate_hardware_variants.py
  python3 scripts/generate_wishbone.py
  python3 scripts/generate_full_hardware.py
  python3 scripts/generate_physics_drive.py
  cmake -S scripts/drive_build -B build/tt02_drive
  cmake --build build/tt02_drive -j2
  export GZ_SIM_SYSTEM_PLUGIN_PATH="$ROOT/build/tt02_drive${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
fi
python3 scripts/generate_level1_oval.py --variant "$variant"
export GZ_SIM_RESOURCE_PATH="$ROOT/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sdf -k "worlds/level1_oval_3lane_$variant.sdf"
config=hardware_bridge
odom_pid=
bridge_pid=
cleanup(){ [[ -z "$bridge_pid" ]] || kill "$bridge_pid" 2>/dev/null || true; [[ -z "$odom_pid" ]] || kill "$odom_pid" 2>/dev/null || true; }
trap cleanup EXIT
if [[ "$variant" != native ]]; then
  config=physics_bridge
  python3 scripts/encoder_odometry_node.py &
  odom_pid=$!
fi
ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:="$ROOT/config/$config.yaml" &
bridge_pid=$!
# GUI, using local GPU by default; do not force software rendering.
gz sim -r "worlds/level1_oval_3lane_$variant.sdf"
