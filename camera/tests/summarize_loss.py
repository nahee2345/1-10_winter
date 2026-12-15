"""Read-only diagnostic; never certify a direct command as guard accepted."""
import csv,json,sys
from pathlib import Path
from collections import Counter
root=Path(sys.argv[1]);transport=sys.argv[2]
files=list(root.glob('track100m_*/lane_1/perception.csv'))
if len(files)!=1:raise SystemExit(f'expected one perception log, found {len(files)}')
p=files[0];rows=list(csv.DictReader(p.open()))
if not rows:raise SystemExit('empty perception log')
tail=rows[-120:]
report={'transport':transport,'independent_ros_guard':transport=='ros2',
        'same_python_timing_boundary_gate':True,
        'direct_guard_acceptance_status':'NOT_COMPARABLE' if transport=='direct' else 'SEE_ROS_AUDIT',
        'tail_states':dict(Counter(r['state'] for r in tail)),
        'tail_mode_reasons':dict(Counter(r['mode_reason'] for r in tail)),
        'tail_yellow_reasons':dict(Counter(r['yellow_guard_reason'] for r in tail)),
        'tail_near_path_counts':dict(Counter(r['near_paths'] for r in tail)),
        'tail_wide_path_counts':dict(Counter(r['wide_paths'] for r in tail)),
        'terminal_frame':rows[-1]}
q=p.parent/'terminal_loss_paths.json'
if q.exists():
    t=json.loads(q.read_text());report['terminal_paths']={k:t.get(k) for k in ('state','yellow_clearance','ros_safety_reason','period_ms','age_ms')}
(root/'loss_diagnostic.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
