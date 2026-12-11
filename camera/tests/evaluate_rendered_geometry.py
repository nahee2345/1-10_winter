"""Evaluation ONLY: nearest truth marking errors, no inferred free space or recall claim."""
import json,sys,math
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
def run(root,truth_path):
    t=json.loads(truth_path.read_text());records=json.loads((root/'perception.json').read_text())
    assert len(records)==6 and len({r['stamp_ns'] for r in records})==3
    p=np.asarray(t['center']);n=np.asarray(t['normal'])
    white=np.concatenate([np.asarray(q)[np.asarray(m,bool)] for q,m in zip(t['tracks'],t['active'])])
    yellow=np.concatenate([p+(np.asarray(t['left'])+.20)[:,None]*n,p+(np.asarray(t['right'])-.20)[:,None]*n])
    trees={'WHITE':cKDTree(white),'YELLOW':cKDTree(yellow)}
    yaw=t['camera_yaw'];R=np.array([[math.cos(yaw),math.sin(yaw)],[-math.sin(yaw),math.cos(yaw)]])
    origin=np.asarray(t['camera_xy']);out=[]
    for r in records:
        for scale in r['scales']:
            for kind,key in [('WHITE','paths'),('YELLOW','yellow_paths')]:
                candidates=scale[key];errors=[]
                for g in candidates:
                    q=np.asarray(g['points_xy_m'],float)
                    assert q.ndim==2 and q.shape[1]==2 and np.isfinite(q).all()
                    e=trees[kind].query(q@R+origin)[0]
                    errors.extend(e.tolist())
                out.append(dict(mode=r['mode'],stamp_ns=r['stamp_ns'],scale=scale['scale'],kind=kind,
                    candidates=len(candidates),samples=len(errors),median_error_m=float(np.median(errors)) if errors else None,
                    p95_error_m=float(np.percentile(errors,95)) if errors else None,
                    fraction_within_50mm=float(np.mean(np.asarray(errors)<=.05)) if errors else None,
                    state='MEASURED' if errors else 'NO_CANDIDATE',topology_state=scale['topology']['state']))
    report=dict(evaluation_only=True,scope='nearest sampled marking accuracy; no recall, occlusion or lane identity certification',records=out)
    (root/'geometry_evaluation.json').write_text(json.dumps(report,indent=2,allow_nan=False))
    print(json.dumps(report,indent=2))
if __name__=='__main__':run(Path(sys.argv[1]),Path(sys.argv[2]))
