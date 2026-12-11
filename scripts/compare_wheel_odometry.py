"""Offline evaluation only. Physical pose never feeds the controller."""
import bisect,csv,json,math,statistics
from pathlib import Path
from wheel_odometry import WheelOdometry
p=Path('results/integration')
def read(name):
    with (p/name).open() as f:return list(csv.DictReader(f))
def t(r):return int(r['sec'])+int(r['nsec'])*1e-9
def yaw(r):
    x,y,z,w=(float(r[k]) for k in ('qx','qy','qz','qw'))
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
def wrap(x):return math.remainder(x,2*math.pi)
def compare(poses,joints):
    by={}
    for r in joints:
        n=r['name'].split('::')[-1]
        if n in ('rear_left_spin','rear_right_spin'):
            by.setdefault(t(r),{})[n]=float(r['position'])
    poses=sorted(poses,key=t)
    ts=[t(r) for r in poses]
    model=WheelOdometry();origin=None;errors=[];travel=0.;previous=None
    for stamp,values in sorted(by.items()):
        if len(values)!=2:continue
        i=bisect.bisect_left(ts,stamp)
        candidates=[k for k in (i-1,i) if 0<=k<len(ts)]
        if not candidates:continue
        k=min(candidates,key=lambda k:abs(ts[k]-stamp))
        if abs(ts[k]-stamp)>.05:continue
        r=poses[k];x,y=float(r['x']),float(r['y']);h=yaw(r)
        if not all(map(math.isfinite,(x,y,h,*values.values()))):continue
        out=model.step(stamp,values['rear_left_spin'],values['rear_right_spin'])
        if origin is None:
            origin=(x,y,h);previous=(x,y)
        if out is None:continue
        travel+=math.hypot(x-previous[0],y-previous[1]);previous=(x,y)
        dx,dy=x-origin[0],y-origin[1];c,s=math.cos(origin[2]),math.sin(origin[2])
        gx,gy=c*dx+s*dy,-s*dx+c*dy
        errors.append((math.hypot(out[0]-gx,out[1]-gy),abs(wrap(out[2]-wrap(h-origin[2])))))
    assert len(errors)>20 and travel>.03,'insufficient aligned motion'
    pos=[e[0] for e in errors];ang=[e[1] for e in errors]
    rmse=math.sqrt(statistics.mean(e*e for e in pos))
    limit=.10+.20*travel
    return dict(samples=len(errors),physical_path_m=travel,position_rmse_m=rmse,position_max_m=max(pos),position_final_m=pos[-1],heading_rmse_deg=math.degrees(math.sqrt(statistics.mean(e*e for e in ang))),heading_final_deg=math.degrees(ang[-1]),diagnostic_position_limit_m=limit,diagnostic_status='WITHIN_PROVISIONAL_BAND' if pos[-1]<=limit else 'REVIEW',scope='offline diagnostic; not official acceptance; does not require zero slip')
if __name__=='__main__':
    report=compare(read('physical_pose.csv'),read('physical_joints.csv'))
    (p/'odometry_comparison.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))
