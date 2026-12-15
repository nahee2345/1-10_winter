"""Separate one-lap CPU milestone; never claim local CUDA or two-lap qualification."""
import json,sys
from pathlib import Path
root=Path(sys.argv[1]);expected=sys.argv[2]
p=list(root.glob('track100m_normal_*/lane_1'))
try:
    if len(p)!=1:raise ValueError('missing or ambiguous run directory')
    p=p[0]
    r=json.loads((p/'run_summary.json').read_text())
    l=json.loads((p/'lap_evaluation.json').read_text())
    ok=(r.get('package_commit')==expected and r.get('transport')=='direct' and
        r.get('perception_backend')=='cpu_ci' and r.get('controller_revision')=='stage73_merge_reseed_v4' and
        r.get('cpu_one_lap_trial') is True and r.get('end')=='ONE_LAP_CPU' and not r.get('error') and
        l.get('status')=='PASS' and l.get('required_laps')==1 and l.get('completed_laps')>=1 and
        l.get('map_sha')=='987e6d248183a027b4b1267a65dcabbfa9ce3a00' and
        r.get('min_yellow_clearance_m',0)>0 and (p/'controller_exit.txt').read_text().strip()=='0')
    report=dict(status='PASS' if ok else 'FAIL',tested_sha=expected,run=r,lap=l,local_cuda_qualification=False)
except (OSError,ValueError,TypeError,KeyError) as e:
    report=dict(status='BLOCKED',tested_sha=expected,error=str(e),local_cuda_qualification=False)
(root/'cpu_one_lap.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
sys.exit(0 if report['status']=='PASS' else 1)
