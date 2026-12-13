"""Offline join of accepted ROS guard commands to publisher evidence."""
import csv,json,sys
from pathlib import Path
root=Path(sys.argv[1]);p=root/'lap_evaluation.json'
if not p.is_file():sys.exit(0)
r=json.loads(p.read_text());summary=root/'run_summary.json';guard=root/'ros_guard.csv'
if not summary.is_file() or not guard.is_file():r.update(ros_transport_status='BLOCKED',status='FAIL')
else:
    run=json.loads(summary.read_text())
    frames=list(csv.DictReader((root/'perception.csv').open()))
    sent={int(f['stamp_ns']) for f in frames if float(f['speed'])>0 and f['state'] in ('TRACKING','RECOVERING_WIDE')}
    accepted={int(f['stamp_ns']) for f in csv.DictReader(guard.open()) if f['event']=='ACCEPTED' and float(f['speed_mps'])>0}
    actual=len(sent&accepted);wall=run.get('output_wall_seconds') or 0
    fps=actual/wall if wall>0 else 0.
    ratio=actual/len(sent) if sent else 0.
    ok=fps>=50 and ratio>=.99
    r.update(perception_backend=run.get('perception_backend','unknown'),transport='ros2',ros_transport_status='PASS' if ok else 'FAIL',ros_guard_accepted_moving=actual,
             ros_guard_acceptance_ratio=ratio,ros_guard_output_fps_wall=fps,
             publisher_output_fps_wall=r.get('output_fps_wall'),output_fps_wall=fps,
             fps_status='PASS' if fps>=50 else 'FAIL')
    if not ok:r['status']='FAIL'
p.write_text(json.dumps(r,indent=2));print(json.dumps(r,indent=2))
