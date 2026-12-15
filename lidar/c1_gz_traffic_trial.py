"""Build and independently evaluate actual Gazebo traffic trial.
Existing traffic model/scheduler and map geometry are pinned by CI.
Ego is parked for this first trial. Truth CSV is evaluator-only, never
consumed by subscriber or tracker. Short offsets are explicitly a test variant.
"""
import argparse,csv,importlib.util,json,math,sys,copy
from pathlib import Path
import xml.etree.ElementTree as E
from statistics import median

def load(name,path):
    s=importlib.util.spec_from_file_location(name,path)
    m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m

def build(traffic,maproot,plugin,out):
    out.mkdir(parents=True,exist_ok=True)
    a=load('existing_traffic',traffic/'camera/scripts/add_lidar_traffic.py')
    g=load('map_geometry',maproot/'gazebo_track_3lane/generate_variable_meshes.py')
    rows,_,_=g.geometry()
    with (out/'variable_reference.csv').open('w') as f:
        w=csv.writer(f);w.writerow(('x','y','right_x','right_y','mid_x','mid_y','left_x','left_y'))
        for x,y,t,k,guides in rows:
            w.writerow((x,y,*(v for d,_ in guides for v in (x-d*math.sin(t),y+d*math.cos(t)))))
    paths=a.routes(out)
    tree=E.parse('worlds/bench.sdf');world=tree.find('world')
    ego=world.find("model[@name='tt02_bumperless']")
    ego.find('pose').text='0 -.70 .0355 0 0 0'
    E.SubElement(ego,'static').text='true'
    # Keep actual chassis and payload occluder visuals; no ego drive.
    for p in ego.findall('plugin'):ego.remove(p)
    for link in ego.findall('link'):
        for sensor in link.findall('sensor'):
            if sensor.get('name')!='rplidar_c1':link.remove(sensor)
    sensor=ego.find(".//sensor[@name='rplidar_c1']")
    assert sensor is not None and sensor.findtext('topic')=='/lidar/c1/snapshot'
    system=a.add(world,'plugin',filename=str(plugin.resolve()),name='tt02::ScriptedTraffic')
    a.add(system,'truth',str((out/'traffic_truth.csv').resolve()))
    for (name,_,kmh,color),(guide,file,s,p),offset in zip(a.TARGETS,paths,(2.,1.,.5)):
        a.target(world,name,a.sample(s,p,offset),color)
        x=a.add(system,'target');a.add(x,'name',name);a.add(x,'route',str(file))
        a.add(x,'offset',offset);a.add(x,'speed',kmh/3.6)
    # Ground follows same 100m map mesh (generated separately in CI).
    folder=maproot/'gazebo_track_3lane'
    road=E.parse(folder/'models/track_variable_100m/model.sdf').find('model')
    road.set('name','ground')
    for u in road.findall('.//uri'):
        if u.text.startswith('model://'):
            file=(folder/'models'/u.text.removeprefix('model://')).resolve()
            assert file.is_file(),file
            u.text=file.as_uri()
    world.remove(world.find("model[@name='ground']"));world.append(road)
    E.indent(tree);tree.write(out/'traffic.sdf',encoding='utf-8',xml_declaration=True)
    meta=dict(ego_world_pose=[0,-.7,.0355,0],targets=[dict(name=n,offset_m=d,speed_kmh=v,guide=g)
         for (n,_,v,_),(g,*_),d in zip(a.TARGETS,paths,(2.,1.,.5))],
         envelope_m=[.5,.25,.3],truth_evaluation_only=True,
         scope='parked mounted ego, original three scripted moving target models, close-start variant')
    (out/'manifest.json').write_text(json.dumps(meta,indent=2))

def check(out):
    scans=[json.loads(l) for l in (out/'scans.jsonl').read_text().splitlines()]
    scans=[s for s in scans if s.get('source')=='gazebo_rolling']
    assert len(scans)>=40,len(scans)
    assert all(s['scan_count']==len(s['raw_ranges']) and 417<=s['scan_count']<=625 for s in scans)
    assert all(not s['lane_change_allowed'] and not s['v3']['overtake_allowed'] for s in scans)
    assert all(s['source_missing']<.20*s['scan_count'] for s in scans)
    truth={}
    for r in csv.DictReader((out/'traffic_truth.csv').open()):
        truth.setdefault(r['name'],[]).append(tuple(float(r[k]) for k in ('sim_s','x','y','yaw_rad')))
    assert set(truth)=={'traffic_1','traffic_2','traffic_3'}
    # Compare observed points against independently recorded target envelopes.
    # Use scan-end nearest truth (+/- 0.15s tolerance for rolling motion).
    # Multiple cars can be occluded. Require positive evidence for each
    # over the run, not detection at every instant.
    hits={k:0 for k in truth};tracked={k:0 for k in truth};travel={}
    for name,rows in truth.items():
        travel[name]=sum(math.hypot(b[1]-a[1],b[2]-a[2]) for a,b in zip(rows,rows[1:]))
    for s in scans:
        stamp=s['stamp'];n=s['scan_count']
        for name,rows in truth.items():
            r=min(rows,key=lambda r:abs(r[0]-stamp))
            if abs(r[0]-stamp)>.15:continue
            _,x,y,yaw=r;c,d=math.cos(yaw),math.sin(yaw)
            def matches(px,py):
                # Ego local rear axle frame -> world. Target origin rear axle.
                dx=px-x;dy=py-.7-y
                xx=c*dx+d*dy;yy=-d*dx+c*dy
                return -.1215-.22<=xx<=.3785+.22 and abs(yy)<=.125+.22
            pts=[]
            for i,rng in enumerate(s['raw_ranges']):
                if isinstance(rng,(int,float)) and .05<=rng<=12:
                    a=-math.pi+i*2*math.pi/n
                    pts.append((.225+rng*math.cos(a),rng*math.sin(a)))
            if any(matches(*p) for p in pts):hits[name]+=1
            if any(any(matches(*p) for p in o['points_m']) for o in s['v3_tracks'] if o['fresh']):
                tracked[name]+=1
    result=dict(frames=len(scans),travel_m=travel,raw_hit_frames=hits,tracked_hit_frames=tracked,
                median_processing_ms=median(s['processing_ms'] for s in scans),
                max_processing_ms=max(s['processing_ms'] for s in scans),
                stationary_v3=True,path_prediction_exercised=False,truth_evaluation_only=True)
    (out/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
    assert all(v>.5 for v in travel.values()),travel
    assert all(v>=3 for v in hits.values()),hits
    assert all(v>=3 for v in tracked.values()),tracked

if __name__=='__main__':
    p=argparse.ArgumentParser();sub=p.add_subparsers(dest='mode',required=True)
    b=sub.add_parser('build')
    for name in ('traffic','maproot','plugin','out'):b.add_argument(name,type=Path)
    c=sub.add_parser('check');c.add_argument('out',type=Path)
    a=p.parse_args()
    if a.mode=='build':build(a.traffic,a.maproot,a.plugin,a.out)
    else:check(a.out)
