"""Post-run independent pose evaluation. Never imported by the controller."""
import argparse,csv,json,math
from pathlib import Path
LAP=8+2*math.pi
def progress(x,y):
    if x>2:return 4+math.atan2(y,x-2)+math.pi/2
    if x< -2:return 8+math.pi+(math.atan2(y,x+2)-math.pi/2)%(2*math.pi)
    return x+2 if y<0 else 4+math.pi+2-x
def evaluate(root):
    rows=list(csv.DictReader((root/'poses.csv').open()))
    if len(rows)<2:return dict(status='BLOCKED',reason='no independent model pose evidence')
    prev=None;travel=0.;max_error=0.;path=0.;last=None;start=None;max_step=0.
    # Use only the interval of the live controller log.
    control=list(csv.DictReader((root/'perception.csv').open()))
    if not control:return dict(status='FAIL',reason='no processed frames')
    lo=int(control[0]['stamp_ns']);hi=int(control[-1]['stamp_ns'])
    rows=[r for r in rows if lo<=int(r['stamp_ns'])<=hi]
    if len(rows)<2:return dict(status='BLOCKED',reason='no timestamp-aligned poses')
    for r in rows:
        x,y=float(r['x']),float(r['y'])
        if not math.isfinite(x+y):return dict(status='FAIL',reason='nonfinite pose')
        q=progress(x,y)%LAP
        if prev is not None:
            travel+=(q-prev+LAP/2)%LAP-LAP/2
            step=math.hypot(x-last[0],y-last[1]);path+=step;max_step=max(max_step,step)
        else:start=(x,y)
        prev=q;last=(x,y)
        max_error=max(max_error,abs(math.hypot(max(abs(x)-2,0),y)-1))
    status='PASS' if travel>=LAP and max_error<=.225 and max_step<=.20 else 'FAIL'
    return dict(status=status,pose_samples=len(rows),progress_m=travel,lap_target_m=LAP,
                path_distance_m=path,max_center_error_m=max_error,max_pose_step_m=max_step,
                start_xy=start,end_xy=last,criterion='one forward lap, center error <= .225m, no >.20m pose jumps')
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args()
    report=evaluate(a.root);(a.root/'lap_evaluation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
