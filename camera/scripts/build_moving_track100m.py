"""Pinned 100m lighting track + unchanged Stage71 hardware and camera."""
import argparse,copy,csv,importlib.util,json,math,subprocess,sys,os
from pathlib import Path
import xml.etree.ElementTree as E
from moving_hardware_profile import hardware_sha,configure_ranging
from build_vehicle_camera_fixture import ROOT,put

MAP_SHA='987e6d248183a027b4b1267a65dcabbfa9ce3a00'

def revision(path):
    return subprocess.check_output(['git','-C',str(path),'rev-parse','HEAD'],text=True).strip()

def lane_geometry(track):
    spec=importlib.util.spec_from_file_location('track_geometry',track/'generate_variable_meshes.py')
    g=importlib.util.module_from_spec(spec);spec.loader.exec_module(g)
    rows,segs,changes=g.geometry()
    records=[]
    for row in rows:
        x,y,t,k,guides=row
        if records and math.hypot(x-records[-1][0],y-records[-1][1])<1e-9:continue
        right=g.section(row)[2][0][1]
        pts=[(x-d*math.sin(t),y+d*math.cos(t)) for d,_ in guides]
        records.append((x,y,right,.675,*(v for p in pts for v in p)))
    center=[r[:2] for r in records]
    lap=sum(math.dist(p,center[(i+1)%len(center)]) for i,p in enumerate(center))
    assert abs(lap-100)<.001 and len(center)>20000
    assert min(math.hypot(r[4],r[5]) for r in records)<.006
    return records,lap,max(b-a for a,b,x,y,t,k,j in segs if not k),changes

def build(hw,track,out,lighting='normal'):
    if lighting not in ('normal','bright','dark','mixed'):raise ValueError('invalid lighting')
    if revision(hw)!=hardware_sha() or revision(track)!=MAP_SHA:raise ValueError('pinned revision mismatch')
    for script in ('generate_integrated_model.py','generate_hardware_variants.py','generate_wishbone.py','generate_full_hardware.py','generate_physics_drive.py'):
        subprocess.run([sys.executable,str(hw/'scripts'/script)],cwd=hw,check=True)
    folder=track/'gazebo_track_3lane'
    subprocess.run([sys.executable,str(folder/'generate_variable_meshes.py')],check=True)
    records,lap,longest,transitions=lane_geometry(folder)
    tree=E.parse(hw/'worlds/physics_fixed_arm_bench.sdf');world=tree.find('world')
    old=world.find("model[@name='ground']");car=world.find("model[@name='tt02_bumperless']")
    if old is None or car is None:raise ValueError('missing original ground/vehicle')
    road=E.parse(folder/'models/track_variable_100m/model.sdf').find('model');road.set('name','ground')
    surface=old.find('link/collision/surface');collision=road.find('link/collision')
    if surface is not None:
        for s in collision.findall('surface'):collision.remove(s)
        collision.append(copy.deepcopy(surface))
    for uri in road.findall('.//uri'):
        file=(folder/'models'/uri.text.removeprefix('model://')).resolve()
        if not file.is_file():raise FileNotFoundError(file)
        uri.text=file.as_uri()
    world.remove(old);world.append(road)
    suffix='' if lighting=='normal' else '_'+lighting
    lighting_world=E.parse(folder/'worlds'/('track_3lane_100m'+suffix+'.sdf')).find('world')
    if lighting_world.findtext('include/uri')!='model://track_variable_100m':raise ValueError('lighting map model mismatch')
    scene=world.find('scene')
    if scene is None:scene=E.SubElement(world,'scene')
    for tag in ('ambient','background','shadows'):
        for e in scene.findall(tag):scene.remove(e)
        scene.append(copy.deepcopy(lighting_world.find('scene/'+tag)))
    for e in world.findall('light'):world.remove(e)
    for e in lighting_world.findall('light'):world.append(copy.deepcopy(e))
    spawn=[0.,0.,.0355,0.,0.,0.];put(car,'pose',' '.join(map(str,spawn))).attrib.clear()
    base=car.find("link[@name='base_link']");old=base.find("sensor[@name='front_camera']")
    sensor=copy.deepcopy(E.parse(ROOT/'worlds/camera_fixture.sdf').find("world/model[@name='camera_fixture']/link/sensor"))
    sensor.set('name','front_camera');put(sensor,'pose',old.findtext('pose'));base.remove(old)
    ranging=configure_ranging(car)
    base.append(sensor)
    assert sum(float(l.findtext('inertial/mass')) for l in car.findall('link'))>2.999999
    assert any(p.get('filename')=='libtt02_drive.so' for p in car.findall('plugin'))
    traffic=None
    traffic_case=os.environ.get('TT02_TRAFFIC_CASE','')
    if traffic_case:
        if not ranging['lidar_enabled']:raise ValueError('traffic test requires C1')
        from single_traffic_fixture import append_target
        traffic=append_target(world,car,records,traffic_case)
    out.mkdir(parents=True,exist_ok=True)
    if traffic is not None:(out/'traffic_fixture.json').write_text(json.dumps(traffic,indent=2))
    E.indent(tree);tree.write(out/'moving_oval.sdf',encoding='utf-8',xml_declaration=True)
    # Evaluation-only reference; controller never reads lane_reference.csv.
    with (out/'lane_reference.csv').open('w') as f:
        writer=csv.writer(f);writer.writerow(['x','y']);writer.writerows(r[4:6] for r in records)
    with (out/'road_center_reference.csv').open('w') as f:
        writer=csv.writer(f);writer.writerow(['x','y']);writer.writerows(r[:2] for r in records)
    with (out/'variable_reference.csv').open('w') as f:
        writer=csv.writer(f);writer.writerow(['x','y','right_inner','left_inner','right_x','right_y','mid_x','mid_y','left_x','left_y']);writer.writerows(records)
    meta=dict(**ranging,hardware_sha=revision(hw),camera_sha=revision(ROOT.parent),map_sha=MAP_SHA,
              world=world.get('name'),height_m=.30,pitch_deg=39.,camera_x_m=.1285,
              self_exclusion_m=[.27,.16],mode='MOVING_EXPERIMENTAL',
              fixed_mount_assumption=True,dynamic_occlusion_certified=False,lane=1,
              track=dict(name='track_3lane_100m',lighting=lighting,center_length_m=100.,
                         model='track_variable_100m',reference_type='road_station',spawn_guide='right',
                         lap_length_m=lap,longest_straight_m=longest,transitions_m=transitions),
              spawn_pose=spawn)
    (out/'mount.json').write_text(json.dumps(meta,indent=2));print(json.dumps(meta,indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('hardware',type=Path);p.add_argument('track',type=Path);p.add_argument('out',type=Path);p.add_argument('--lighting',choices=('normal','bright','dark','mixed'),default='normal');a=p.parse_args()
    build(a.hardware.resolve(),a.track.resolve(),a.out.resolve(),a.lighting)
