"""Moving-target independent evidence; never feeds ego control."""
import csv,json,math,sys
from pathlib import Path
import numpy as np

def separation(x,y,h,tx,ty,th,front,rear,half):
    u=np.array([math.cos(h),math.sin(h)]);v=np.array([-u[1],u[0]])
    a=np.array([math.cos(th),math.sin(th)]);b=np.array([-a[1],a[0]])
    d=np.array([tx,ty])+a*(front-rear)/2-np.array([x,y])-u*.1285
    # Largest SAT axis gap is a conservative lower bound on rectangle distance.
    return max(abs(d@axis)-(.2485*abs(u@axis)+.0945*abs(v@axis)
                +(front+rear)/2*abs(a@axis)+half*abs(b@axis))
               for axis in (u,v,a,b))

def evaluate(root):
    required=('traffic_fixture.json','traffic_truth.csv','run_summary.json','poses.csv','perception.csv')
    if not all((root/f).is_file() for f in required):return dict(status='BLOCKED',reason='missing moving target evidence')
    fixture=json.loads((root/'traffic_fixture.json').read_text());run=json.loads((root/'run_summary.json').read_text())
    if fixture.get('target_static') is not False:return dict(status='FAIL',reason='target not configured to move')
    with (root/'traffic_truth.csv').open() as f:t=[r for r in csv.DictReader(f) if r['name']==fixture['target_name']]
    with (root/'poses.csv').open() as f:p=list(csv.DictReader(f))
    with (root/'perception.csv').open() as f:cmd=list(csv.DictReader(f))
    if len(t)<2 or len(p)<2 or len(cmd)<2:return dict(status='BLOCKED',reason='insufficient moving evidence')
    ts=np.array([float(r['sim_s']) for r in t])
    x=np.array([float(r['x']) for r in t]);y=np.array([float(r['y']) for r in t])
    h=np.unwrap([float(r['yaw_rad']) for r in t])
    if not np.isfinite(np.column_stack((ts,x,y,h))).all() or np.any(np.diff(ts)<=0):
        return dict(status='FAIL',reason='invalid target truth')
    begin,end=int(cmd[0]['stamp_ns'])/1e9,int(cmd[-1]['stamp_ns'])/1e9
    gaps=[];longitudinal=[];times=[];relative=[]
    front,rear,half=(float(fixture[k]) for k in ('front_extent_m','rear_extent_m','half_width_m'))
    for r in p:
        s=int(r['stamp_ns'])/1e9
        if not max(begin,ts[0])<=s<=min(end,ts[-1]):continue
        ex,ey=float(r['x']),float(r['y'])
        qx,qy,qz,qw=(float(r[k]) for k in ('qx','qy','qz','qw'))
        eh=math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))
        tx,ty,th=np.interp(s,ts,x),np.interp(s,ts,y),np.interp(s,ts,h)
        gaps.append(separation(ex,ey,eh,tx,ty,th,front,rear,half));times.append(s)
        if math.cos(eh-th)>.85 and math.hypot(tx-ex,ty-ey)<6:
            longitudinal.append((tx-ex)*math.cos(th)+(ty-ey)*math.sin(th))
            relative.append((s,longitudinal[-1],-(tx-ex)*math.sin(th)+(ty-ey)*math.cos(th),math.atan2(math.sin(eh-th),math.cos(eh-th)),ex,ey))
    if len(gaps)<2 or not np.isfinite(gaps).all():return dict(status='BLOCKED',reason='missing aligned finite ego poses')
    distance=float(np.hypot(np.diff(x),np.diff(y)).sum())
    passed=any(z<-.7 for z in longitudinal[1:]) and longitudinal[0]>.7 if longitudinal else False
    # Independently verify return to the moving target's original guide after passing.
    # Require a sustained aligned relative pose, not the controller's state alone.
    returned=False;passed_at=None;return_since=None
    changed=False;change_since=None;change_pose=None;change_duration=0.;prev_s=None
    for s,dx,dy,heading,ex,ey in relative:
        # Independent straight-road lateral displacement and heading gate.
        # Do not count stopped, isolated samples or a sign flip as completion.
        if .32<=abs(dy)<=.58 and abs(heading)<=.075 and (prev_s is None or s-prev_s<=.15):
            if change_since is None:change_since=s;change_pose=(ex,ey)
            change_duration=max(change_duration,s-change_since)
            if s-change_since>=.35 and math.hypot(ex-change_pose[0],ey-change_pose[1])>=.10:changed=True
        else:change_since=None;change_pose=None
        prev_s=s
        if dx<-.7 and passed_at is None:passed_at=s
        if passed_at is not None and dx<-.7 and abs(dy)<=.09:
            if return_since is None:return_since=s
            if s-return_since>=.35:returned=True
        else:return_since=None
    coverage=times[0]-begin<=.25 and end-times[-1]<=.25 and max(np.diff(times))<=.25 and max(np.diff(ts))<=.25
    safe=min(gaps)>=.10
    # No PASS without actual overtaking and independently confirmed safety.
    ok=bool(coverage and safe and distance>1 and passed and run.get('end')=='TIME_LIMIT'
            and not run.get('error') and run.get('lidar_scan_status')=='PASS'
            and changed and run.get('experimental_lane_change_completed',0)>0
            and returned and run.get('experimental_return_completed',0)>0
            and run.get('lidar_lane_change_allowed') and run.get('min_yellow_clearance_m',0)>0)
    return dict(status='PASS' if ok else 'FAIL',target_static=False,target_distance_m=distance,
        minimum_sampled_clearance_lower_bound_m=float(min(gaps)),required_safety_gap_m=.10,
        clearance_status='PASS' if safe and coverage else 'FAIL',aligned_pose_coverage=bool(coverage),
        passed_target=bool(passed),actual_lane_change_status='PASS' if changed else 'FAIL',
        lane_change_aligned_duration_s=change_duration,returned_to_original_guide=bool(returned),
        actual_return_status='PASS' if ok else 'UNVERIFIED',actual_overtake_status='PASS' if ok else 'UNVERIFIED',
        lane_change_allowed=bool(run.get('lidar_lane_change_allowed')),termination=run.get('end'),
        scope='scripted moving envelope; sampled geometry only, no continuous-time certification')

if __name__=='__main__':
    root=Path(sys.argv[1]);r=evaluate(root)
    (root/'lap_evaluation.json').write_text(json.dumps(r,indent=2));print(json.dumps(r,indent=2))
