"""Independent pose-based evaluation; never used for autonomous commands.
A stationary same-lane stop is not a completed lap/overtake.
"""
import csv,json,math,sys
from pathlib import Path
import numpy as np

def overlap(x,y,yaw,tx,ty,target_front=.377,target_rear=.12,target_half_width=.0945):
    # Conservative original envelope, fixed target heading 0.
    c,s=math.cos(yaw),math.sin(yaw)
    center=np.array([x+.1285*c,y+.1285*s]);target=np.array([tx+(target_front-target_rear)/2,ty])
    d=center-target
    u=np.array([c,s]);v=np.array([-s,c]);ex=np.array([1.,0.]);ey=np.array([0.,1.])
    for axis in (u,v,ex,ey):
        r=.2485*abs(axis@u)+.0945*abs(axis@v)+(target_front+target_rear)/2*abs(axis@ex)+target_half_width*abs(axis@ey)
        if abs(axis@d)>r:return False
    return True

def evaluate(root):
    required=('traffic_fixture.json','run_summary.json','poses.csv','perception.csv','traffic_scan_points.jsonl')
    if not all((root/f).is_file() for f in required):return dict(status='BLOCKED',reason='missing traffic evidence')
    fixture=json.loads((root/'traffic_fixture.json').read_text())
    run=json.loads((root/'run_summary.json').read_text());tx,ty,*_=fixture['rear_axle_pose']
    front,rear,half_width=(float(fixture[k]) for k in ('front_extent_m','rear_extent_m','half_width_m'))
    with (root/'poses.csv').open() as f:rows=list(csv.DictReader(f))
    with (root/'perception.csv').open() as f:cmd=list(csv.DictReader(f))
    if not cmd or len(rows)<2:return dict(status='BLOCKED',reason='insufficient pose/control evidence')
    first,last=int(cmd[0]['stamp_ns']),int(cmd[-1]['stamp_ns'])
    poses={}
    for r in rows:
        stamp=int(r['stamp_ns'])
        if not first<=stamp<=last:continue
        x,y=float(r['x']),float(r['y'])
        qx,qy,qz,qw=(float(r[k]) for k in ('qx','qy','qz','qw'))
        yaw=math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))
        poses[stamp]=(x,y,yaw)
    if len(poses)<2:return dict(status='BLOCKED',reason='insufficient aligned poses')
    ts=np.array(sorted(poses),dtype=np.int64);p=np.array([poses[int(t)] for t in ts])
    if not np.isfinite(p).all():return dict(status='FAIL',reason='nonfinite pose')
    gap_ms=float(np.diff(ts).max()/1e6)
    collisions=sum(overlap(x,y,yaw,tx,ty,front,rear,half_width) for x,y,yaw in p)
    hits=0;valid=0
    for line in (root/'traffic_scan_points.jsonl').read_text().splitlines():
        r=json.loads(line)
        if not r['valid']:continue
        j=int(np.searchsorted(ts,r['stamp_ns']));pool=[i for i in (j-1,j) if 0<=i<len(ts)]
        if not pool:continue
        i=min(pool,key=lambda n:abs(int(ts[n])-r['stamp_ns']))
        if abs(int(ts[i])-r['stamp_ns'])>50_000_000:continue
        valid+=1
        if not r['points_m']:continue
        z=np.array(r['points_m']);x,y,h=p[i];c,s=math.cos(h),math.sin(h)
        xx=x+c*z[:,0]-s*z[:,1];yy=y+s*z[:,0]+c*z[:,1]
        if np.any((xx>=tx-rear-.08)&(xx<=tx+front+.08)&(np.abs(yy-ty)<=half_width+.08)):hits+=1
    reasons=[r['lidar_reason'] for r in cmd]
    slow=reasons.count('LIDAR_OBSERVED_SLOW');stop=reasons.count('LIDAR_OBSERVED_STOP')
    tail=p[ts>=ts[-1]-1_000_000_000]
    stopped=bool(len(tail)>=2 and np.linalg.norm(np.diff(tail[:,:2],axis=0),axis=1).sum()<=.05)
    remaining=float(tx-rear-(p[-1,0]+.377))
    # Measure conservative longitudinal gap while still behind in the same lane.
    front_x=p[:,0]+.3785*np.cos(p[:,2])+.0945*np.abs(np.sin(p[:,2]))
    minimum_gap=float(np.min(tx-rear-front_x)) if fixture['case']=='same' else None
    passed=bool(np.max(p[:,0])>=tx+1.)
    common=bool(run.get('end')=='TIME_LIMIT' and not run.get('error') and run.get('lidar_control_enabled') and run.get('lidar_scan_status')=='PASS' and gap_ms<=250 and hits>=2 and collisions==0 and run.get('min_yellow_clearance_m',0)>0)
    if fixture['case']=='same':
        ok=common and (slow+stop)>0 and stopped and .10<=remaining<=1.0 and minimum_gap>=.10 and not passed
    else:
        ok=common and passed and slow==0 and stop==0
    return dict(status='PASS' if ok else 'FAIL',case=fixture['case'],target_count=1,
        target_static=True,target_source_sha=fixture.get('target_source_sha'),target_dimensions_m=fixture.get('target_dimensions_m'),observed_target_scan_frames=hits,aligned_valid_scans=valid,
        sampled_envelope_overlaps=collisions,pose_max_gap_ms=gap_ms,
        lidar_obstacle_slow_frames=slow,lidar_obstacle_stop_frames=stop,
        actual_stationary_last_second=stopped,final_longitudinal_gap_m=remaining,minimum_longitudinal_gap_m=minimum_gap,required_safety_gap_m=.10,
        passed_target=passed,actual_overtake_status='NOT_IMPLEMENTED',
        lane_change_allowed=False,termination=run.get('end'),package_commit=run.get('package_commit'),
        scope='stationary target only; sampled nominal footprint evaluation, not dynamic TTC or overtaking certification')
if __name__=='__main__':
    root=Path(sys.argv[1]);r=evaluate(root)
    (root/'lap_evaluation.json').write_text(json.dumps(r,indent=2));print(json.dumps(r,indent=2))
