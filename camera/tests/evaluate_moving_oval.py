"""Independent lane-specific lap and measured speed evaluation; never used in control."""
import argparse,csv,json,math
from pathlib import Path

def progress(x,y,r=1.):
    if x>2:return 4+r*(math.atan2(y,x-2)+math.pi/2)
    if x< -2:return 8+math.pi*r+r*((math.atan2(y,x+2)-math.pi/2)%(2*math.pi))
    return x+2 if y<0 else 4+math.pi*r+2-x

def evaluate(root):
    meta=json.loads((root/'mount.json').read_text())
    lane=int(meta.get('lane',2));r=float(meta.get('lane_radius_m',1.))
    if lane not in (1,2,3) or abs(r-(.55,1.,1.45)[lane-1])>1e-9:
        raise ValueError('invalid target lane')
    lap=8+2*math.pi*r
    if not all((root/f).is_file() for f in ('poses.csv','perception.csv','run_summary.json')):
        return dict(status='BLOCKED',lane=lane,reason='missing run evidence')
    run=json.loads((root/'run_summary.json').read_text())
    control=list(csv.DictReader((root/'perception.csv').open()))
    if not control:return dict(status='FAIL',lane=lane,reason='no processed frames')
    lo=int(control[0]['stamp_ns']);hi=int(control[-1]['stamp_ns'])
    rows=[p for p in csv.DictReader((root/'poses.csv').open()) if lo<=int(p['stamp_ns'])<=hi]
    if len(rows)<2:return dict(status='BLOCKED',lane=lane,reason='no timestamp-aligned poses')
    travel=distance=max_error=max_step=max_gap=0.;prev=None;last=None;start=None
    first_stamp=int(rows[0]['stamp_ns']);last_stamp=first_stamp
    first_lap_seconds=first_lap_distance=None
    for p in rows:
        x,y=float(p['x']),float(p['y']);ts=int(p['stamp_ns'])
        if not math.isfinite(x+y):return dict(status='FAIL',lane=lane,reason='nonfinite pose')
        q=progress(x,y,r)%lap
        if prev is not None:
            dt=(ts-last_stamp)/1e9
            if dt<=0:return dict(status='FAIL',lane=lane,reason='nonmonotonic pose time')
            dq=(q-prev+lap/2)%lap-lap/2
            step=math.hypot(x-last[0],y-last[1])
            if first_lap_seconds is None and travel<lap<=travel+dq:
                fraction=(lap-travel)/dq
                first_lap_seconds=(last_stamp-first_stamp)/1e9+dt*fraction
                first_lap_distance=distance+step*fraction
            travel+=dq;distance+=step
            max_step=max(max_step,step);max_gap=max(max_gap,dt)
        else:start=(x,y)
        prev=q;last=(x,y);last_stamp=ts
        max_error=max(max_error,abs(math.hypot(max(abs(x)-2,0),y)-r))
    duration=(last_stamp-first_stamp)/1e9
    target=run.get('target_speed_kmh')
    actual=first_lap_distance/first_lap_seconds*3.6 if first_lap_seconds else None
    # Same lane deviation and jump bounds as stage58; additionally reject
    # insufficient sampling or a start on the wrong lane.
    status='PASS' if (first_lap_seconds is not None and travel>=lap and max_error<=.225
        and max_step<=.20 and max_gap<=.25 and math.hypot(start[0],start[1]+r)<=.225
        and run.get('end')=='TIME_LIMIT') else 'FAIL'
    return dict(status=status,lane=lane,radius_m=r,pose_samples=len(rows),
        target_speed_kmh=target,actual_first_lap_mean_kmh=actual,
        actual_trial_mean_kmh=distance/duration*3.6,first_lap_seconds=first_lap_seconds,
        progress_m=travel,lap_target_m=lap,completed_laps=max(0,int(travel/lap)),
        path_distance_m=distance,max_center_error_m=max_error,max_pose_step_m=max_step,
        max_pose_gap_s=max_gap,start_xy=start,end_xy=last,termination=run.get('end'),
        processed_frames=run.get('processed'),tracking_frames=run.get('tracking'),
        criterion='forward lap, target lane error <= .225m, pose step <= .20m, gap <= .25s, time-limit termination',
        speed_note='Measured speed reported separately; no speed-tolerance PASS threshold specified.')
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args()
    report=evaluate(a.root);(a.root/'lap_evaluation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
