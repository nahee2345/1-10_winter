#!/usr/bin/env bash
# Independent fresh physics run per lane, unique outputs, no pose feedback.
set -euo pipefail
cd "$(dirname "$0")/../.."
speed="${1:-3}"
case "$speed" in 3|6|8|10|11) ;; *) echo 'speed must be 3, 6, 8, 10 or 11 km/h' >&2;exit 2;; esac
export TT02_TEST_SPEED_KMH="$speed"
straight="${2:-4}"
case "$straight" in 4|15) ;; *) echo "straight must be 4 or 15 m" >&2;exit 2;; esac
export TT02_TEST_STRAIGHT_M="$straight"
seconds=30
if [[ "$speed" == 10 ]]; then seconds=45; fi
if [[ "$straight" == 15 ]]; then seconds=90; fi
profile="${3:-legacy}"
args=()
export TT02_TEST_INNER_RADIUS_M=.55
case "$profile" in
  legacy) [[ "$speed" != 11 ]] || { echo '11 km/h requires stage69' >&2;exit 2; };;
  accuracy)
    [[ "$speed" == 6 && "$straight" == 15 ]] || { echo 'accuracy requires 6 km/h and 15 m' >&2;exit 2; }
    seconds=150;args+=(--accuracy);;
  stage60)
    [[ "$speed" == 6 && "$straight" == 15 ]] || { echo 'stage60 requires 6 km/h and 15 m' >&2;exit 2; }
    seconds=120;args+=(--stage60-baseline);;
  stage66)
    [[ "$speed" == 8 && "$straight" == 15 ]] || { echo 'stage66 requires 8 km/h and 15 m' >&2;exit 2; }
    export TT02_TEST_INNER_RADIUS_M=.50
    seconds=120;args+=(--stage66);;
  stage67)
    [[ "$speed" == 10 && "$straight" == 15 ]] || { echo 'stage67 requires 10 km/h and 15 m' >&2;exit 2; }
    export TT02_TEST_INNER_RADIUS_M=.50
    seconds=120;args+=(--stage67);;
  stage68)
    [[ "$speed" == 10 && "$straight" == 15 ]] || { echo 'stage68 requires 10 km/h and 15 m' >&2;exit 2; }
    export TT02_TEST_INNER_RADIUS_M=.50
    seconds=120;args+=(--stage68);;
  stage69)
    [[ "$speed" == 11 && "$straight" == 15 ]] || { echo 'stage69 requires 11 km/h and 15 m' >&2;exit 2; }
    export TT02_TEST_INNER_RADIUS_M=.50
    seconds=120;args+=(--stage69);;
  stage70)
    [[ "$speed" == 11 && "$straight" == 15 ]] || { echo 'stage70 requires 11 km/h and 15 m' >&2;exit 2; }
    export TT02_TEST_INNER_RADIUS_M=.50
    seconds=120;args+=(--stage70);;
  stage71)
    [[ "$speed" == 11 && "$straight" == 15 ]] || { echo 'stage71 requires 11 km/h and 15 m' >&2;exit 2; }
    export TT02_TEST_INNER_RADIUS_M=.50
    seconds=120;args+=(--stage71);;
  stage72)
    [[ "$speed" == 11 && "$straight" == 15 ]] || { echo 'stage72 requires 11 km/h and 15 m' >&2;exit 2; }
    export TT02_TEST_INNER_RADIUS_M=.50 TT02_ROS2=1 ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-72}"
    set +u;source /opt/ros/jazzy/setup.bash;set -u
    seconds=120;args+=(--stage71 --ros2)
    if [[ "${TT02_CPU_CI:-0}" == 1 ]]; then args+=(--backend cpu);fi;;
  *) echo 'unsupported profile' >&2;exit 2;;
esac
if [[ "$profile" != stage72 ]]; then unset TT02_ROS2 TT02_CPU_CI;fi
mkdir -p "$PWD/gpu_results"
base="$(mktemp -d "$PWD/gpu_results/moving_oval_${speed}kmh_${straight}m_${profile}_XXXXXXXX")"
pid=
cleanup(){
    if [[ -n "$pid" ]]; then
        kill -TERM -- "-$pid" 2>/dev/null || true
        for _ in {1..20}; do
            if ! kill -0 -- "-$pid" 2>/dev/null; then break; fi
            sleep .1
        done
        kill -KILL -- "-$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
        pid=
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
lanes="${4:-all}"
case "$lanes" in all) selected=(1 2 3);; 1|2|3) selected=("$lanes");; *) echo 'lane selection must be all, 1, 2 or 3' >&2;exit 2;; esac
for lane in "${selected[@]}"; do
    out="$base/lane_$lane";mkdir -p "$out"
    export TT02_PARTITION="tt02-$(basename "$base")-lane-$lane"
    export GZ_PARTITION="$TT02_PARTITION"
    echo "=== Lane $lane / $speed km/h / $straight m straight ==="
    setsid bash camera/tests/run_moving_oval.sh "$lane" "$out" >"$out/gazebo.log" 2>&1 &
    pid=$!
    ready=0
    for _ in {1..180}; do
        if ! kill -0 "$pid" 2>/dev/null; then break; fi
        if [[ -s "$out/live_bridge.so" ]] && timeout 3 gz topic -l 2>/dev/null | grep -Fxq '/camera/sim_ideal'; then
            ready=1;break
        fi
        sleep 1
    done
    if [[ "$ready" == 1 ]]; then
        # Record failure without skipping remaining independent lanes.
        set +e
        python camera/tests/drive_moving_oval.py "$out" --speed-kmh "$speed" --seconds "$seconds" "${args[@]}" 2>&1 | tee "$out/controller.log"
        rc=${PIPESTATUS[0]}
        set -e
        printf '%s\n' "$rc" >"$out/controller_exit.txt"
        if [[ -f "$out/run_summary.json" ]]; then
            python camera/tests/evaluate_moving_oval.py "$out" | tee "$out/evaluation.log" || true
        fi
    else
        echo "Lane $lane startup BLOCKED; see $out/gazebo.log"
        tail -n 20 "$out/gazebo.log"
    fi
    cleanup
done
python - "$base" "$speed" "$straight" "$profile" "$lanes" <<'PY'
import json,sys
from pathlib import Path
base=Path(sys.argv[1]);results=[]
selected=(1,2,3) if sys.argv[5]=='all' else (int(sys.argv[5]),)
for i in selected:
    root=base/f'lane_{i}';p=root/'lap_evaluation.json'
    r=json.loads(p.read_text()) if p.is_file() else dict(lane=i,status='BLOCKED',reason='missing completed evaluation')
    if (root/'controller_exit.txt').is_file() and (root/'controller_exit.txt').read_text().strip()!='0':
        r['status']='FAIL';r['reason']=r.get('error') or 'controller exited with error'
    results.append(r)
summary=dict(profile=sys.argv[4],straight_length_m=float(sys.argv[3]),target_speed_kmh=float(sys.argv[2]),results=results,tested_lanes=list(selected),tested_lanes_pass=all(r['status']=='PASS' for r in results),all_lanes_pass=all(r['status']=='PASS' for r in results) if len(selected)==3 else None,all_speed_pass=all(r.get('speed_status')=='PASS' for r in results) if len(selected)==3 and float(sys.argv[2])>8 else None)
(base/'summary.json').write_text(json.dumps(summary,indent=2))
print(json.dumps(summary,indent=2));print('Evidence:',base)
PY
