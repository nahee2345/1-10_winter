#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
profile="${1:-normal}"
case "$profile" in normal|bright|dark|mixed) ;; *) echo "Use normal|bright|dark|mixed" >&2; exit 2;; esac
REPO="$(cd "${2:-$ROOT/..}" && pwd)"
variant="${3:-fixed}"
case "$variant" in fixed|native) ;; *) echo 'Use fixed or native.' >&2; exit 2;; esac
if [[ "$profile" == normal ]]; then
  python3 "$ROOT/generate_variable_meshes.py"
  track_model=track_variable_100m
else
  python3 "$ROOT/generate_meshes.py"
  track_model=track_3lane_100m
fi
cd "$REPO"
source /opt/ros/jazzy/setup.bash
python3 scripts/generate_integrated_model.py
if [[ "$variant" == fixed ]]; then
  python3 scripts/generate_hardware_variants.py
  python3 scripts/generate_wishbone.py
  python3 scripts/generate_full_hardware.py
  python3 scripts/generate_physics_drive.py
  cmake -S scripts/drive_build -B build/tt02_drive
  cmake --build build/tt02_drive -j2
  export GZ_SIM_SYSTEM_PLUGIN_PATH="$REPO/build/tt02_drive${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
  bench=physics_fixed_arm_bench; config=physics_bridge
else
  bench=integrated_bench; config=hardware_bridge
fi
base="$ROOT/worlds/track_3lane_100m_${variant}.sdf"
out="$ROOT/worlds/generated/track_3lane_100m_${variant}_${profile}.sdf"
python3 "$ROOT/integrate_tt02.py" "$REPO/worlds/$bench.sdf" "$base" --model "$track_model"
python3 "$ROOT/apply_lighting.py" "$profile" "$base" "$out"
export GZ_SIM_RESOURCE_PATH="$ROOT/models:$REPO/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sdf -k "$out"
odom_pid=; bridge_pid=
cleanup(){ [[ -z "$bridge_pid" ]] || kill "$bridge_pid" 2>/dev/null || true; [[ -z "$odom_pid" ]] || kill "$odom_pid" 2>/dev/null || true; }
trap cleanup EXIT
if [[ "$variant" == fixed ]]; then python3 scripts/encoder_odometry_node.py & odom_pid=$!; fi
ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:="$REPO/config/$config.yaml" & bridge_pid=$!
gz sim -r "$out"
