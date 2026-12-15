"""No IMU or encoder inputs to perception. Physical world poses are written
by a separate evaluation process and read ONLY after the native scan run."""
import argparse,bisect,csv,json,math,time,statistics
from pathlib import Path
import xml.etree.ElementTree as E
from c1_tracking import Pose,interp,xy
from c1_gz_moving_ego import build as build_moving,pose_at,stamp,yaw,read
from c1_relative import MOUNT_X,NOMINAL,shadow,mount_shadows
from c1_prediction_v2 import Box,overlap

def build(a):
    build_moving(a.traffic,a.maproot,a.plugin,a.out,a.hardware)
    path=a.out/'moving_traffic.sdf';tree=E.parse(path)
    ego=tree.find("world/model[@name='tt02_bumperless']")
    for l in ego.findall('link'):
        for s in l.findall('sensor'):
            if s.get('type')!='gpu_lidar':l.remove(s)
    # Remove telemetry publishers, not internal wheel state used by physics drive.
    for p in ego.findall('plugin'):
        if p.get('name')!='tt02::Drive':ego.remove(p)
    sensor=ego.find(".//sensor[@name='rplidar_c1']")
    assert abs(float(sensor.findtext('pose').split()[2])+.0335-a.height_mm/1000)<1e-8
    if a.scenario=='closing':
        # Keep the same three target models and scheduler. Slow the first
        # target on the ego guide, move the other two ahead in adjacent lanes.
        w=tree.find('world');system=w.find("plugin[@name='tt02::ScriptedTraffic']")
        for t,offset,speed in zip(system.findall('target'),(1.40,5.,9.),(.25,5/3.6,7/3.6)):
            t.find('offset').text=str(offset);t.find('speed').text=str(speed)
            rr=list(csv.reader(open(t.findtext('route'))))
            arc=[float(z[0]) for z in rr];i=bisect.bisect_right(arc,offset)-1
            u,v=rr[i],rr[i+1];f=(offset-arc[i])/(arc[i+1]-arc[i])
            x,y=(float(u[j])+f*(float(v[j])-float(u[j])) for j in (1,2))
            yaw=math.atan2(float(v[2])-float(u[2]),float(v[1])-float(u[1]))
            w.find("model[@name='"+t.findtext('name')+"']/pose").text=f'{x} {y} 0 0 0 {yaw}'
    E.indent(tree);tree.write(path,encoding='utf-8',xml_declaration=True)
    assert len(ego.findall('.//sensor'))==1
    meta=json.loads((a.out/'manifest.json').read_text())
    meta.update(scenario=a.scenario,scan_height_mm=a.height_mm,imu_input=False,encoder_input=False,absolute_pose_estimated=False,
                scope='C1-only native relative perception; physical drive and three scripted cars; truth offline only')
    (a.out/'manifest.json').write_text(json.dumps(meta,indent=2))

def collect(out):
    from gz.transport13 import Node
    from gz.msgs10.pose_v_pb2 import Pose_V
    node=Node()
    with (out/'ego_truth.csv').open('w',buffering=1) as f:
        w=csv.writer(f);w.writerow(('sec','nsec','x','y','z','qx','qy','qz','qw'))
        def cb(msg):
            t=msg.header.stamp
            for p in msg.pose:
                if p.name=='tt02_bumperless':
                    q=p.orientation;a=p.position
                    w.writerow((t.sec,t.nsec,a.x,a.y,a.z,q.x,q.y,q.z,q.w))
        if not node.subscribe(Pose_V,'/world/bench/pose/info',cb):raise RuntimeError('evaluation pose subscription failed')
        while True:time.sleep(1)

def check(out):
    meta=json.loads((out/'manifest.json').read_text());boxes=mount_shadows(meta.get('scan_height_mm',104.8));scenario=meta.get('scenario','straight')
    scans=[json.loads(l) for l in (out/'scans.jsonl').read_text().splitlines()]
    scans=[s for s in scans if s.get('source')=='gazebo_rolling']
    assert len(scans)>=60 and all(s['relative_only'] and s['ego_pose'] is None and not s['overtake_allowed'] for s in scans)
    poses=sorted({stamp(r):Pose(float(r['x']),float(r['y']),yaw(r)) for r in read(out/'ego_truth.csv')}.items())
    pt=[r[0] for r in poses]
    targets={}
    for r in read(out/'traffic_truth.csv'):
        targets.setdefault(r['name'],[]).append((float(r['sim_s']),Pose(float(r['x']),float(r['y']),float(r['yaw_rad']))))
    assert set(targets)=={'traffic_1','traffic_2','traffic_3'}
    tt={k:[r[0] for r in rs] for k,rs in targets.items()}
    def target(k,t):return pose_at(targets[k],tt[k],t,max_gap=.22)
    def ego(t):return pose_at(poses,pt,t,max_gap=.10)
    def inside(p,q,pad=.065):
        dx,dy=p[0]-q.x,p[1]-q.y;c,s=math.cos(q.yaw),math.sin(q.yaw)
        return -.1215-pad<=c*dx+s*dy<=.3785+pad and abs(-s*dx+c*dy)<=.125+pad
    def hitbox(p):
        lo,hi,w=NOMINAL;x,y=xy(p,(lo+hi)/2,0.)
        return Box(x,y,p.yaw,(hi-lo)/2+.035,w+.035)
    rawhit={k:0 for k in targets};unmaskedhit=dict(rawhit);tracked=dict(rawhit)
    retained=total=0;aligned=0;confusion=dict(tp=0,fp=0,tn=0,fn=0)
    review_misses=0;physical=[];current_overlap=0;current_misses=0
    for s in scans:
        t=s['stamp'];n=s['scan_count'];acq=s['acquisition_s'];ep=ego(t)
        if ep is None:continue
        aligned+=1;physical.append((ep[0].x,ep[0].y))
        fresh=[tuple(p) for o in s['objects'] if o['fresh'] for p in o['points']]
        pointset={(round(x,7),round(y,7)) for x,y in fresh}
        rawnames=set();avail=set();seen=set()
        for i,r in enumerate(s['raw_ranges']):
            if not isinstance(r,(float,int)) or not .05<=r<=12:continue
            rt=t-acq+acq*i/(n-1);p=ego(rt)
            if p is None:continue
            a=-math.pi+i*2*math.pi/n;local=(MOUNT_X+r*math.cos(a),r*math.sin(a));world=xy(p[0],*local)
            for k in targets:
                q=target(k,rt)
                if q is None or not inside(world,q[0]):continue
                rawnames.add(k)
                if not shadow(a,boxes):
                    avail.add(k);total+=1
                    if (round(local[0],7),round(local[1],7)) in pointset:
                        seen.add(k);retained+=1
        for k in rawnames:rawhit[k]+=1
        for k in avail:unmaskedhit[k]+=1
        for k in seen:tracked[k]+=1
        # Evaluate realized motion, not all counterfactual collisions. Predicted
        # TTC uses apparent relative velocity and is only a diagnostic.
        if t+1.<=min(pt[-1],*(rs[-1][0] for rs in targets.values())):
            actual=False;valid=True
            for i in range(21):
                f=t+i*.05;p=ego(f)
                if p is None:valid=False;break
                for k in targets:
                    q=target(k,f)
                    if q is None:valid=False;break
                    q=q[0];x,y=xy(q,.1285,0.)
                    if overlap(hitbox(p[0]),Box(x,y,q.yaw,.25,.125)):
                        actual=True
                        if i==0:
                            current_overlap+=1
                            if not s['possible_review']:current_misses+=1
            if valid:
                pred=s['nominal_ttc_s'] is not None
                confusion['tp' if pred and actual else 'fp' if pred else 'fn' if actual else 'tn']+=1
                if actual and not s['possible_review']:review_misses+=1
    travel=sum(math.dist(a,b) for a,b in zip(physical,physical[1:]))
    report=dict(scenario=scenario,scan_height_mm=meta.get('scan_height_mm',104.8),frames=len(scans),aligned_frames=aligned,ego_travel_m=travel,
        raw_target_hit_frames=rawhit,unmasked_target_hit_frames=unmaskedhit,
        retained_target_hit_frames=tracked,visible_return_retention=retained/max(1,total),
        nominal_future_confusion=confusion,possible_review_misses=review_misses,
        current_overlap_samples=current_overlap,current_overlap_review_misses=current_misses,
        median_processing_ms=statistics.median(s['processing_ms'] for s in scans),
        max_processing_ms=max(s['processing_ms'] for s in scans),
        median_masked_fraction=statistics.median(s['masked_fraction'] for s in scans),
        imu_used=False,encoder_used=False,absolute_pose_available=False,
        actual_collision_certified=False,truth_evaluation_only=True,
        observed_overlap_frames=sum(any(o.get('observed_overlap',False) for o in s['objects']) for s in scans),
        raw_ttc_frames=sum(any(o.get('raw_predicted_ttc_s') is not None for o in s['objects']) for s in scans))
    (out/'relative_summary.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
    assert aligned>=50 and travel>.3,'insufficient physical motion evidence'
    assert total>0 and retained/total>=.95,'lost visible target returns'
    assert sum(tracked.values())>=10,'insufficient target evidence'
    assert all(tracked[k]>=.90*unmaskedhit[k] for k in targets),'lost visible target frame'
    assert report['max_processing_ms']<=100.,'native processing budget'
    assert review_misses==0 and current_misses==0,'missed realized risk review'
    if scenario=='closing':
        assert confusion['tp']+confusion['fn']>=5,('no sufficient positive approach evidence',confusion)
        assert confusion['tp']>=3,('no sufficient nominal detection evidence',confusion)
    else:
        assert confusion['tn']+confusion['fp']>=20,'insufficient negative frames'
        assert confusion['fp']/max(1,confusion['tn']+confusion['fp'])<=.30,('false nominal rate exceeds provisional 30%',confusion)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('mode',choices=['build','collect','check']);p.add_argument('out',type=Path)
    for n in ('hardware','traffic','maproot','plugin'):p.add_argument('--'+n,type=Path)
    p.add_argument('--height-mm',type=float,default=104.8);p.add_argument('--scenario',choices=['straight','turn','closing'],default='straight')
    a=p.parse_args()
    if a.mode=='build':build(a)
    elif a.mode=='collect':collect(a.out)
    else:check(a.out)
