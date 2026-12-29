#!/usr/bin/env bash
# Stage73 baseline, native Gazebo transport only; no ROS nodes or topic bridge.
set -euo pipefail
cd "$(dirname "$0")/../.."
unset TT02_PREDICTIVE_PASS TT02_EARLY_PASS TT02_BRAKE_ENVELOPE TT02_OVERTAKE_SHADOW TT02_ROS2 TT02_CPU_CI TT02_DIRECT_DIAGNOSTIC TT02_ROS_IMAGE_BACKEND TT02_CORRIDOR_CONTROL TT02_STAGE75 TT02_STAGE77 TT02_WIDE_RANGE TT02_BATCH_ROOT TT02_TRAFFIC_CASE TT02_TRAFFIC_MOVING TT02_EXPERIMENTAL_OVERTAKE TT02_TRAFFIC_COUNT
export TT02_VARIABLE_BRANCH=1 TT02_BOUNDARY_CONTROL=1
export TT02_DIRECT_REFINE="${TT02_DIRECT_REFINE:-12}"
case "$TT02_DIRECT_REFINE" in 0|1|2|3|4|5|6|7|8|9|10|11|12) ;; *) echo 'TT02_DIRECT_REFINE must be 0 through 12' >&2;exit 2;; esac
python camera/tests/test_direct_refine.py
# Headless by default, even if an older terminal exported TT02_GUI=1.
export TT02_GUI="${TT02_GAZEBO_GUI:-0}"
case "$TT02_GUI" in 0|1) ;; *) echo 'TT02_GAZEBO_GUI must be 0 or 1' >&2;exit 2;; esac
if [[ "${TT02_MONITOR:-1}" == 1 ]]; then
    monitor_file="$(bash camera/tests/run_camera_monitor.sh ensure)"
    export TT02_CAMERA_MONITOR_FILE="$monitor_file"
    export TT02_MONITOR_ACTIVE_FILE="$(dirname "$TT02_CAMERA_MONITOR_FILE")/active"
    exec 9>"$(dirname "$TT02_CAMERA_MONITOR_FILE")/run.lock"
    flock -n 9 || { echo 'A monitored test is already running' >&2;exit 1; }
else
    unset TT02_CAMERA_MONITOR_FILE TT02_MONITOR_ACTIVE_FILE
fi
export TT02_VEHICLE_PROFILE="${TT02_VEHICLE_PROFILE:-c1}"
case "$TT02_VEHICLE_PROFILE" in legacy|c1) ;; *) echo 'vehicle profile must be legacy or c1' >&2;exit 2;; esac
if [[ ( "$TT02_DIRECT_REFINE" == 11 || "$TT02_DIRECT_REFINE" == 12 ) && "$TT02_VEHICLE_PROFILE" == c1 ]]; then
    export TT02_LIDAR_CONTROL="${TT02_LIDAR_CONTROL:-1}"
else
    export TT02_LIDAR_CONTROL="${TT02_LIDAR_CONTROL:-0}"
fi
case "$TT02_LIDAR_CONTROL" in 0|1) ;; *) echo 'lidar control must be 0 or 1' >&2;exit 2;; esac
if [[ "$TT02_LIDAR_CONTROL" == 1 && ( ( "$TT02_DIRECT_REFINE" != 11 && "$TT02_DIRECT_REFINE" != 12 ) || "$TT02_VEHICLE_PROFILE" != c1 ) ]]; then
    echo 'lidar control requires R11/R12 and c1' >&2;exit 2
fi
case "${1:-normal}" in
  all) exec bash camera/tests/run_variable_four_maps.sh ;;
  traffic-moving|traffic-moving-2|traffic-moving-3|traffic-moving-10|traffic-moving-10-pace|traffic-moving-10-shadow|traffic-moving-10-brake|traffic-moving-10-early|traffic-moving-10-predictive)
    [[ "$TT02_LIDAR_CONTROL" == 1 ]] || { echo 'traffic requires active C1 guard' >&2;exit 2; }
    export TT02_TRAFFIC_CASE=same TT02_TRAFFIC_MOVING=1 TT02_EXPERIMENTAL_OVERTAKE=1
    case "$1" in traffic-moving-10|traffic-moving-10-pace|traffic-moving-10-shadow|traffic-moving-10-brake|traffic-moving-10-early|traffic-moving-10-predictive) export TT02_TRAFFIC_COUNT=10;; traffic-moving-2) export TT02_TRAFFIC_COUNT=2;; traffic-moving-3) export TT02_TRAFFIC_COUNT=3;; *) export TT02_TRAFFIC_COUNT=1;; esac
    # Explicit experimental comparison mode: keep the successful baseline
    # command unchanged and use the existing fresh-scan/observed-guide pace gate.
    if [[ "$1" == traffic-moving-10-pace ]]; then
        [[ "$TT02_DIRECT_REFINE" == 12 && "$TT02_VEHICLE_PROFILE" == c1 ]] || { echo 'pace trial requires R12 and c1' >&2;exit 2; }
        export TT02_SPEED6=1 TT02_REQUIRED_LAPS=10 TT02_TRAFFIC_SECONDS=1200
    fi
    if [[ "$1" == traffic-moving-10-shadow ]]; then
        [[ "$TT02_DIRECT_REFINE" == 12 && "$TT02_VEHICLE_PROFILE" == c1 ]] || { echo 'shadow trial requires R12 and c1' >&2;exit 2; }
        export TT02_SPEED6=0 TT02_OVERTAKE_SHADOW=1 TT02_REQUIRED_LAPS=10 TT02_TRAFFIC_SECONDS=1200
    fi
    if [[ "$1" == traffic-moving-10-predictive ]]; then
        export TT02_PREDICTIVE_PASS=1 TT02_EARLY_PASS=1
        python camera/tests/test_predictive_pass.py
    fi
    if [[ "$1" == traffic-moving-10-predictive || "$1" == traffic-moving-10-brake || "$1" == traffic-moving-10-early ]]; then
        if [[ "$1" == traffic-moving-10-early ]]; then export TT02_EARLY_PASS=1; fi
        [[ "$TT02_DIRECT_REFINE" == 12 && "$TT02_VEHICLE_PROFILE" == c1 ]] || { echo 'brake trial requires R12 and c1' >&2;exit 2; }
        export TT02_SPEED6=0 TT02_OVERTAKE_SHADOW=1 TT02_BRAKE_ENVELOPE=1 TT02_REQUIRED_LAPS=10 TT02_TRAFFIC_SECONDS=1200
    fi
    lighting="${2:-normal}"
    case "$lighting" in normal|bright|dark|mixed) ;; *) echo 'Use normal|bright|dark|mixed for traffic lighting' >&2;exit 2;; esac
    exec bash camera/tests/run_track100m.sh "$lighting" two-laps fast ;;
  traffic-same|traffic-adjacent)
    [[ "$TT02_LIDAR_CONTROL" == 1 ]] || { echo 'traffic requires active C1 guard' >&2;exit 2; }
    export TT02_TRAFFIC_CASE="${1#traffic-}"
    exec bash camera/tests/run_track100m.sh normal two-laps fast ;;
  normal|bright|dark|mixed)
    python camera/tests/test_control_scale.py
    python camera/tests/test_variable_branch_control.py
    python camera/tests/test_yellow_envelope_control.py
    exec bash camera/tests/run_track100m.sh "${1:-normal}" two-laps fast ;;
  *) echo 'Use normal|bright|dark|mixed|all|traffic-same|traffic-adjacent|traffic-moving|traffic-moving-2|traffic-moving-3|traffic-moving-10|traffic-moving-10-pace|traffic-moving-10-shadow|traffic-moving-10-brake|traffic-moving-10-early|traffic-moving-10-predictive' >&2;exit 2 ;;
esac
