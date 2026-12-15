"""Offline join of accepted ROS guard commands to publisher evidence."""
import csv,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from fps_policy import fps_policy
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
    stamps=[int(f['stamp_ns']) for f in frames]
    sim_seconds=(max(stamps)-min(stamps))/1e9 if len(stamps)>1 else None
    backend=run.get('perception_backend','unknown')
    policy=fps_policy(backend,actual,wall,sim_seconds)
    ok=policy['fps_status']=='PASS' and ratio>=.99
    r.update(perception_backend=backend,transport='ros2',ros_transport_status='PASS' if ok else 'FAIL',ros_guard_accepted_moving=actual,
             ros_guard_acceptance_ratio=ratio,ros_guard_output_fps_wall=fps,
             ros_guard_output_fps_sim=policy['moving_fps_sim'],
             publisher_output_fps_wall=r.get('output_fps_wall'),output_fps_wall=fps,
             **policy)
    if not ok:r['status']='FAIL'
p.write_text(json.dumps(r,indent=2));print(json.dumps(r,indent=2))
