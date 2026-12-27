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
  *) echo 'profile must be legacy, accuracy, stage60, stage66, stage67, stage68, stage69, stage70 or stage71' >&2;exit 2;;
esac
mkdir -p "$PWD/gpu_results"
if [[ "${TT02_TRACK100M:-0}" == 1 ]]; then
    [[ "$profile" == stage71 && "${4:-all}" == 1 ]] || { echo '100m trial requires stage71 lane 1' >&2;exit 2; }
    seconds=150
    export TT02_TRACK_LIGHTING="${TT02_TRACK_LIGHTING:-normal}"
    case "$TT02_TRACK_LIGHTING" in normal|bright|dark|mixed) ;; *) exit 2;; esac
    base="$(mktemp -d "${TT02_BATCH_ROOT:-$PWD/gpu_results}/track100m_${TT02_TRACK_LIGHTING}_stage71_lane1_XXXXXXXX")"
    evaluator=camera/tests/evaluate_track100m.py
    if [[ -n "${TT02_TRAFFIC_CASE:-}" ]]; then
        case "$TT02_TRAFFIC_CASE" in same|adjacent) ;; *) exit 2;; esac
        seconds=15
        evaluator=camera/tests/evaluate_single_traffic.py
        if [[ "${TT02_TRAFFIC_MOVING:-0}" == 1 ]]; then
            seconds="${TT02_TRAFFIC_SECONDS:-150}"
            case "$seconds" in 25|60|150|1200) ;; *) echo 'TT02_TRAFFIC_SECONDS must be 25, 60, 150 or 1200' >&2;exit 2;; esac
            evaluator=camera/tests/evaluate_moving_traffic.py
        fi
        base="$(mktemp -d "$PWD/gpu_results/traffic_${TT02_TRAFFIC_CASE}_XXXXXXXX")"
    fi
else
    base="$(mktemp -d "$PWD/gpu_results/moving_oval_${speed}kmh_${straight}m_${profile}_XXXXXXXX")"
    evaluator=camera/tests/evaluate_moving_oval.py
fi
pid=
out=
monitor_status(){
    if [[ -n "${TT02_MONITOR_ACTIVE_FILE:-}" && -n "$out" ]]; then printf '%s\n' "$1" > "$out/monitor_status"; fi
}
cleanup(){
    if [[ -n "$out" && -f "$out/monitor_status" ]] && grep -Eq '^(STARTING|RUNNING)$' "$out/monitor_status"; then monitor_status STOPPED; fi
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
    if [[ -n "${TT02_MONITOR_ACTIVE_FILE:-}" ]]; then
        monitor_status STARTING
        # Atomic pointer update; independent viewer follows this run.
        printf '%s\n' "$out" > "${TT02_MONITOR_ACTIVE_FILE}.tmp"
        mv -f "${TT02_MONITOR_ACTIVE_FILE}.tmp" "$TT02_MONITOR_ACTIVE_FILE"
        python - "$TT02_CAMERA_MONITOR_FILE" <<'PYMON'
import fcntl,sys
with open(sys.argv[1],'r+b') as f:
    fcntl.flock(f,fcntl.LOCK_EX);f.write(b'\0'*8);f.flush()
PYMON
    fi
    export TT02_PARTITION="tt02-$(basename "$base")-lane-$lane"
    export GZ_PARTITION="$TT02_PARTITION"
    if [[ "${TT02_TRACK100M:-0}" == 1 ]]; then echo "=== $TT02_TRACK_LIGHTING 100m track / Lane 1 / $speed km/h ===";else echo "=== Lane $lane / $speed km/h / $straight m straight ===";fi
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
        monitor_status RUNNING
        # Record failure without skipping remaining independent lanes.
        set +e
        python camera/tests/drive_moving_oval.py "$out" --speed-kmh "$speed" --seconds "$seconds" "${args[@]}" 2>&1 | tee "$out/controller.log"
        rc=${PIPESTATUS[0]}
        set -e
        printf '%s\n' "$rc" >"$out/controller_exit.txt"
        if [[ "$rc" == 0 ]]; then monitor_status FINISHED; else monitor_status FAILED; fi
        if [[ -f "$out/run_summary.json" ]]; then
            python "$evaluator" "$out" | tee "$out/evaluation.log" || true
        fi
    else
        monitor_status BLOCKED
        echo "Lane $lane startup BLOCKED; see $out/gazebo.log"
        tail -n 20 "$out/gazebo.log"
    fi
    cleanup
done
python - "$base" "$speed" "$straight" "$profile" "$lanes" "$seconds" <<'PY'
import json,sys,os
from pathlib import Path
base=Path(sys.argv[1]);results=[]
selected=(1,2,3) if sys.argv[5]=='all' else (int(sys.argv[5]),)
for i in selected:
    root=base/f'lane_{i}';p=root/'lap_evaluation.json'
    r=json.loads(p.read_text()) if p.is_file() else dict(lane=i,status='BLOCKED',reason='missing completed evaluation')
    if (root/'controller_exit.txt').is_file() and (root/'controller_exit.txt').read_text().strip()!='0':
        r['status']='FAIL';r['reason']=r.get('error') or 'controller exited with error'
        if 'endurance_status' in r:r['endurance_status']='FAIL'
        if 'performance_goal_status' in r:r['performance_goal_status']='FAIL'
    results.append(r)
summary=dict(profile=sys.argv[4],straight_length_m=float(sys.argv[3]),target_speed_kmh=float(sys.argv[2]),results=results,tested_lanes=list(selected),tested_lanes_pass=all(r['status']=='PASS' for r in results),all_lanes_pass=all(r['status']=='PASS' for r in results) if len(selected)==3 else None,all_speed_pass=all(r.get('speed_status')=='PASS' for r in results) if len(selected)==3 and float(sys.argv[2])>8 else None)
if os.environ.get('TT02_TRACK100M')=='1':
    summary.pop('straight_length_m',None);summary.update(track='track_3lane_100m',lighting=os.environ['TT02_TRACK_LIGHTING'],trial_seconds=int(sys.argv[6]),required_laps=int(os.environ.get('TT02_REQUIRED_LAPS','2')) if os.environ.get('TT02_TRAFFIC_MOVING')=='1' and int(sys.argv[6])>=150 else None,traffic_case=os.environ.get('TT02_TRAFFIC_CASE'))
if os.environ.get('TT02_TRAFFIC_COUNT')=='10':
    summary['tested_lanes_pass_scope']='10-target endurance only; performance goals reported separately'
    for field,key in (('endurance_status','tested_lanes_endurance_pass'),('performance_goal_status','tested_lanes_performance_goal_pass')):
        values=[r.get(field) for r in results]
        summary[key]=False if 'FAIL' in values else True if values and all(v=='PASS' for v in values) else None
(base/'summary.json').write_text(json.dumps(summary,indent=2))
print(json.dumps(summary,indent=2));print('Evidence:',base)
PY
# Local diagnostic archive only. Never upload logs or delete the originals.
archive="$(realpath "$base")/diagnostics.tar.gz"
if (cd "$base" && find . -maxdepth 2 -type f \
    \( -name '*.csv' -o -name '*.json' -o -name '*.log' -o -name 'traffic_scan_points.jsonl' -o -name 'controller_exit.txt' -o -name 'boundary*.png' -o -name 'boundary*.jpg' \) \
    -print0 | tar --null -T - -czf "$archive.tmp") && mv "$archive.tmp" "$archive"; then
    echo "Diagnostics: $archive"
else
    echo "Diagnostic archive creation failed; originals retained: $base" >&2
fi

