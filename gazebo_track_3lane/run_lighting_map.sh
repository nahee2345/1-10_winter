#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
profile="${1:-normal}"
case "$profile" in normal) suffix="" ;; bright|backlight|dark|mixed) suffix="_$profile" ;; *) echo 'Use normal|bright|backlight|dark|mixed' >&2; exit 2;; esac
if [[ $# -gt 0 ]]; then shift; fi
python3 "$ROOT/generate_meshes.py"
export GZ_SIM_RESOURCE_PATH="$ROOT/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
world="$ROOT/worlds/track_3lane_100m$suffix.sdf"
gz sdf -k "$world"
exec gz sim -r "$world" "$@"
