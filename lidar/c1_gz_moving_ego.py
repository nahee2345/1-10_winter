"""Actual Gazebo rolling scans + joint-based odometry; offline synchronized
V3 replay. Independent world poses are used only for evaluation. No camera
path/zone input: projected motion path is diagnostic, never control authority.
"""
import argparse,bisect,csv,json,math,sys,time,statistics
from pathlib import Path
import xml.etree.ElementTree as E
from c1_tracking import Pose,Knot,interp
from c1_core import Scan
from c1_pipeline_v3 import FrontC1V3
from c1_gz_traffic_trial import build as parked_build
from c1_imu_fusion import integrate
from c1_prediction_v2 import Box,overlap,ego_box

def build(traffic,maproot,plugin,out,hardware):
    # Reuse exact previous traffic routes/models. Replace only parked ego with
    # the updated full sensor/drive vehicle, not a fabricated moving box.
    parked_build(traffic,maproot,plugin,out)
    tree=E.parse(out/'traffic.sdf');w=tree.find('world')
    old=w.find("model[@name='tt02_bumperless']")
    ht=E.parse(hardware/'worlds/physics_fixed_arm_bench.sdf')
    ego=ht.find("world/model[@name='tt02_bumperless']")
    ego.find('pose').text='0 0 .0355 0 0 0'
    # Isolate lidar workload; camera geometry stays in hardware source.
    for l in ego.findall('link'):
        for s in l.findall('sensor'):
            if s.get('type')=='camera':l.remove(s)
            elif s.get('type')=='imu':s.find('topic').text='/hardware/imu'
    assert ego.find(".//sensor[@name='rplidar_c1']/topic").text=='/lidar/c1/snapshot'
    assert any(p.get('name')=='tt02::Drive' for p in ego.findall('plugin'))
    w.remove(old);w.append(ego)
    # Ensure absolute resource paths point to updated hardware model.
    for u in ego.findall('.//uri'):
        if u.text.startswith('model://'):
            f=(hardware/'models'/u.text.removeprefix('model://')).resolve()
            assert f.is_file(),f
            u.text=f.as_uri()
    E.indent(tree);tree.write(out/'moving_traffic.sdf',encoding='utf-8',xml_declaration=True)
    meta=json.loads((out/'manifest.json').read_text())
    meta.update(ego_world_pose=[0,0,.0355,0],scope='moving physical TT02 drive; actual rolling scan; offline odometry replay; camera disabled for isolation')
    (out/'manifest.json').write_text(json.dumps(meta,indent=2))

def stamp(r):return int(r['sec'])+int(r['nsec'])*1e-9
def read(path):
    with path.open() as f:return list(csv.DictReader(f))
def yaw(r):
    x,y,z,w=(float(r[k]) for k in ('qx','qy','qz','qw'))
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))

def pose_at(rows,ts,t,max_gap=.08):
    i=bisect.bisect_left(ts,t)
    if i<len(ts) and abs(ts[i]-t)<1e-8:return rows[i][1:]
    if i==0 or i==len(ts) or ts[i]-ts[i-1]>max_gap:return None
    a,b=rows[i-1],rows[i];f=(t-a[0])/(b[0]-a[0])
    p=interp(a[1],b[1],f)
    return (p,*(x+(y-x)*f for x,y in zip(a[2:],b[2:])))

def projected(p,v,w):
    out=[]
    for i in range(11):
        t=i*.1
        if abs(w)<1e-6:q=Pose(p.x+v*t*math.cos(p.yaw),p.y+v*t*math.sin(p.yaw),p.yaw)
        else:q=Pose(p.x+v/w*(math.sin(p.yaw+w*t)-math.sin(p.yaw)),
                    p.y+v/w*(math.cos(p.yaw)-math.cos(p.yaw+w*t)),p.yaw+w*t)
        out.append(Knot(t,q))
    return out

def check(out,hardware):
    sys.path.insert(0,str(hardware/'scripts'))
    from steering_odometry import curvature
    names=('rear_left_spin','rear_right_spin','front_left_steer','front_right_steer')
    by={}
    for r in read(Path('results/integration/physical_joints.csv')):
        name=r['name'].split('::')[-1]
        if name in names:by.setdefault(stamp(r),{})[name]=float(r['position'])
    samples=[(t,*(values[k] for k in names)) for t,values in sorted(by.items()) if all(k in values for k in names)]
    gyro=sorted({float(r['sim_s']):float(r['gyro_z_rad_s']) for r in read(out/'imu.csv')}.items())
    rows,coverage=integrate(samples,gyro,curvature)
    baseline,_=integrate(samples,[],curvature,weight=0.)
    assert len(gyro)>20 and coverage>=.90,(len(gyro),coverage)
    assert len(rows)>20,'insufficient joint telemetry'
    ts=[r[0] for r in rows]
    raw=[json.loads(l) for l in (out/'scans.jsonl').read_text().splitlines()]
    scans=[s for s in raw if s.get('source')=='gazebo_rolling']
    f=FrontC1V3();records=[];skipped=0
    # Do not load any truth before perception and prediction are finished.
    for s in scans:
        t=s['stamp'];acq=s['acquisition_s']
        a=pose_at(rows,ts,t-acq);b=pose_at(rows,ts,t)
        if a is None or b is None:skipped+=1;continue
        p,v,w=b
        scan=Scan(tuple(float('nan') if x is None else float(x) for x in s['raw_ranges']),
                  -math.pi,2*math.pi/s['scan_count'],t)
        begin=time.perf_counter()
        f.ingest(scan,a[0],p,acq)
        rep=f.report(t,p,(v*math.cos(p.yaw),v*math.sin(p.yaw)),
                     paths={'follow':projected(p,v,w)},advise=False)
        ms=(time.perf_counter()-begin)*1000
        records.append(dict(stamp=t,pose=[p.x,p.y,p.yaw],v=v,w=w,
             ms=ms,health=rep['health'],risks=rep['path_risks'],
             overtake_allowed=rep['overtake_allowed'],
             tracks=[dict(id=q.id,points=q.points,velocity=q.velocity) for q in f.tracks if q.stamp==t]))
    with (out/'v3_replay.jsonl').open('w') as h:
        for r in records:h.write(json.dumps(r,allow_nan=False)+'\n')
    assert len(records)>=20,(len(records),skipped)
    assert all(not r['overtake_allowed'] for r in records)
    assert any('follow' in r['risks'] for r in records)
    # Evaluation only: align odom origin to actual initial physical pose.
    truthrows=read(Path('results/integration/physical_pose.csv'))
    poses=sorted((stamp(r),Pose(float(r['x']),float(r['y']),yaw(r))) for r in truthrows)
    pt=[r[0] for r in poses]
    origin=pose_at(poses,pt,rows[0][0])
    assert origin is not None,'missing aligned physical pose origin'
    o=origin[0];c,d=math.cos(o.yaw),math.sin(o.yaw)
    targets={}
    for r in read(out/'traffic_truth.csv'):
        targets.setdefault(r['name'],[]).append((float(r['sim_s']),float(r['x']),float(r['y']),float(r['yaw_rad'])))
    assert set(targets)=={'traffic_1','traffic_2','traffic_3'}
    hits={k:0 for k in targets};errors=[];baseline_errors=[];heading_errors=[];physical=[];heading=[]
    confusion=dict(tp=0,fp=0,tn=0,fn=0);near_conflicts=0
    for r in records:
        t=r['stamp'];actual=pose_at(poses,pt,t)
        if actual is None:continue
        p=actual[0];physical.append((p.x,p.y));heading.append(p.yaw)
        x,y,h=r['pose'];errors.append(math.hypot(o.x+c*x-d*y-p.x,o.y+d*x+c*y-p.y))
        heading_errors.append(abs(math.remainder(o.yaw+h-p.yaw,2*math.pi)))
        base=pose_at(baseline,ts,t)
        if base is not None:
            bp=base[0];baseline_errors.append(math.hypot(o.x+c*bp.x-d*bp.y-p.x,o.y+d*bp.x+c*bp.y-p.y))
        # Compare to independently observed future swept padded envelope.
        if t+1.<=min(pt[-1],*(rs[-1][0] for rs in targets.values())):
            actual_hit=False;complete=True
            for i in range(21):
                future=t+i*.05;ep=pose_at(poses,pt,future)
                if ep is None:complete=False;break
                for rs in targets.values():
                    z=min(rs,key=lambda q:abs(q[0]-future))
                    if abs(z[0]-future)>.08:complete=False;break
                    _,tx,ty,th=z
                    target=Box(tx+.1285*math.cos(th),ty+.1285*math.sin(th),th,.25,.125)
                    if overlap(ego_box(ep[0],.045),target):actual_hit=True
            risk=r['risks'].get('follow',{})
            if complete and risk:
                predicted=risk.get('nominal_ttc_s') is not None
                confusion['tp' if predicted and actual_hit else 'fp' if predicted else 'fn' if actual_hit else 'tn']+=1
        risk=r['risks'].get('follow',{})
        if risk.get('nominal_ttc_s') is not None and risk['nominal_ttc_s']<=.25+abs(r['v'])/2.:
            near_conflicts+=1
        for k,rs in targets.items():
            z=min(rs,key=lambda q:abs(q[0]-t))
            if abs(z[0]-t)>.15:continue
            _,tx,ty,th=z;u,v=math.cos(th),math.sin(th)
            def match(pt):
                x,y=pt;dx=o.x+c*x-d*y-tx;dy=o.y+d*x+c*y-ty
                return -.1215-.20<=u*dx+v*dy<=.3785+.20 and abs(-v*dx+u*dy)<=.325
            if any(any(match(p) for p in q['points']) for q in r['tracks']):hits[k]+=1
    travel=sum(math.dist(a,b) for a,b in zip(physical,physical[1:]))
    ttravel={k:sum(math.hypot(b[1]-a[1],b[2]-a[2]) for a,b in zip(rs,rs[1:])) for k,rs in targets.items()}
    summary=dict(frames=len(scans),aligned_frames=len(records),skipped=skipped,
      ego_travel_m=travel,ego_heading_change_rad=max(heading)-min(heading) if heading else None,
      targets_travel_m=ttravel,tracked_hit_frames=hits,gyro_coverage=coverage,baseline_position_rmse_m=math.sqrt(statistics.mean(e*e for e in baseline_errors)),heading_rmse_deg=math.degrees(math.sqrt(statistics.mean(e*e for e in heading_errors))),observed_future_confusion=confusion,near_nominal_conflict_frames=near_conflicts,position_rmse_m=math.sqrt(statistics.mean(e*e for e in errors)) if errors else None,
      nominal_conflict_frames=sum(r['risks'].get('follow',{}).get('nominal_ttc_s') is not None for r in records),
      possible_conflict_frames=sum(r['risks'].get('follow',{}).get('possible_ttc_s') is not None for r in records),
      median_replay_ms=statistics.median(r['ms'] for r in records),max_replay_ms=max(r['ms'] for r in records),
      truth_evaluation_only=True,offline_replay=True,camera_boundary_verified=False)
    (out/'moving_summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary))
    assert len(errors)>=20 and travel>.30,'insufficient actual ego movement'
    assert all(v>.5 for v in ttravel.values())
    assert all(v>=3 for v in hits.values()),hits
    assert summary['position_rmse_m']<=.15,('position RMSE exceeds provisional 15 cm',summary['position_rmse_m'])
    assert summary['heading_rmse_deg']<=8.,('heading RMSE exceeds provisional 8 degrees',summary['heading_rmse_deg'])
    assert summary['max_replay_ms']<=100.,'replay budget exceeded'
    assert confusion['fn']==0,('missed actual future padded overlap',confusion)

if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('mode',choices=['build','check'])
    ap.add_argument('out',type=Path);ap.add_argument('hardware',type=Path)
    ap.add_argument('--traffic',type=Path);ap.add_argument('--maproot',type=Path);ap.add_argument('--plugin',type=Path)
    a=ap.parse_args()
    if a.mode=='build':build(a.traffic,a.maproot,a.plugin,a.out,a.hardware)
    else:check(a.out,a.hardware)
