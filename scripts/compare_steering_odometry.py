"""Offline same-timestamp comparison; no tuning against physical pose."""
import bisect,math,json,statistics
from compare_wheel_odometry import read,t,yaw,wrap
from steering_odometry import SteeringOdometry
from pathlib import Path

def compare(poses,joints):
    names=('rear_left_spin','rear_right_spin','front_left_steer','front_right_steer')
    grouped={}
    for row in joints:
        name=row['name'].split('::')[-1]
        if name in names:grouped.setdefault(t(row),{})[name]=float(row['position'])
    poses=sorted(poses,key=t);ts=[t(r) for r in poses]
    # Fixed a-priori candidates; all evaluated over identical samples.
    models={name:SteeringOdometry(w) for name,w in [('wheel',0.),('blend_50',.5),('steering',1.)]}
    errors={n:[] for n in models}
    origin=previous=None;travel=0.;truth_yaw=0.;last_heading=None
    for stamp,values in sorted(grouped.items()):
        if any(n not in values for n in names):continue
        i=bisect.bisect_left(ts,stamp)
        ks=[k for k in (i-1,i) if 0<=k<len(ts)]
        if not ks:continue
        k=min(ks,key=lambda k:abs(ts[k]-stamp))
        if abs(ts[k]-stamp)>.05:continue
        r=poses[k];x,y=float(r['x']),float(r['y']);h=yaw(r)
        if not all(map(math.isfinite,(x,y,h,*values.values()))):continue
        if max(abs(values[n]) for n in names[2:])>.65:continue
        out={n:m.step(stamp,*(values[k] for k in names)) for n,m in models.items()}
        if origin is None:origin=(x,y,h);previous=(x,y);last_heading=h
        truth_yaw+=wrap(h-last_heading);last_heading=h
        travel+=math.hypot(x-previous[0],y-previous[1]);previous=(x,y)
        if any(v is None for v in out.values()):continue
        dx,dy=x-origin[0],y-origin[1];c,s=math.cos(origin[2]),math.sin(origin[2])
        gx,gy=c*dx+s*dy,-s*dx+c*dy
        for n,v in out.items():
            errors[n].append((math.hypot(v[0]-gx,v[1]-gy),abs(wrap(v[2]-wrap(h-origin[2]))),models[n].unwrapped_yaw-truth_yaw))
    assert min(map(len,errors.values()))>20 and travel>.03,'insufficient aligned motion'
    report={}
    for n,e in errors.items():
        report[n]={'samples':len(e),'position_rmse_m':math.sqrt(statistics.mean(a*a for a,b,c in e)),
          'position_final_m':e[-1][0],'heading_rmse_deg':math.degrees(math.sqrt(statistics.mean(b*b for a,b,c in e))),
          'heading_final_deg':math.degrees(e[-1][1]),'unwrapped_heading_error_deg':math.degrees(e[-1][2])}
    return {'physical_path_m':travel,'truth_unwrapped_heading_deg':math.degrees(truth_yaw),
        'candidates':report,'scope':'offline comparison only; simulated steering measurements; no ground truth used in estimators; no change to deployed wheel odometry or acceptance'}
if __name__=='__main__':
    report=compare(read('physical_pose.csv'),read('physical_joints.csv'))
    Path('results/integration/steering_odometry_comparison.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))
