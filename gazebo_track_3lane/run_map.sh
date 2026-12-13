#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
python3 "$ROOT/generate_variable_meshes.py"
export GZ_SIM_RESOURCE_PATH="$ROOT/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
command -v gz >/dev/null || { echo 'Gazebo Harmonic (gz) is required.' >&2; exit 1; }
gz sdf -k "$ROOT/worlds/track_3lane_100m.sdf"
exec gz sim -r "$ROOT/worlds/track_3lane_100m.sdf" "$@"
