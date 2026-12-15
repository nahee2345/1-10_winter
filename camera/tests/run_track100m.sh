#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
if [[ "${TT02_CPU_CI:-0}" == 1 && "${TT02_ROS2:-0}" != 1 && "${TT02_DIRECT_DIAGNOSTIC:-0}" != 1 ]]; then echo 'CPU CI requires ROS2' >&2;exit 2;fi
export TT02_TRACK100M=1
export TT02_TRACK_LIGHTING="${1:-normal}"
case "$TT02_TRACK_LIGHTING" in normal|bright|dark|mixed) ;; *) echo 'Use normal|bright|dark|mixed' >&2;exit 2;; esac
case "${2:-initial}" in initial) unset TT02_TWO_LAP_TRIAL;; two-laps) export TT02_TWO_LAP_TRIAL=1;; *) echo "Use initial or two-laps" >&2;exit 2;; esac
case "${3:-full}" in full) unset TT02_CONTROL_ONLY;; fast) export TT02_CONTROL_ONLY=1;; *) echo 'Use full or fast' >&2;exit 2;; esac
speed=11
if [[ "${TT02_CORRIDOR_CONTROL:-0}" == 1 ]]; then speed=15;fi
exec bash camera/tests/run_all_lanes.sh "$speed" 15 stage71 1
