"""Pinned 100m lighting track + unchanged Stage71 hardware and camera."""
import argparse,copy,csv,importlib.util,json,math,subprocess,sys
from pathlib import Path
import xml.etree.ElementTree as E
from build_oval_camera_fixture import HARDWARE_SHA
from build_vehicle_camera_fixture import ROOT,put

MAP_SHA='f38db16ae4d392f9fb0805575d9efa14acd3cd66'

def revision(path):
    return subprocess.check_output(['git','-C',str(path),'rev-parse','HEAD'],text=True).strip()

def lane_geometry(track):
    spec=importlib.util.spec_from_file_location('track_geometry',track/'generate_meshes.py')
    g=importlib.util.module_from_spec(spec);spec.loader.exec_module(g)
    rows,length,longest=g.geometry()
    # Positive offset is left of travel; inside of the initial left turn.
    points=[(x+.45*nx,y+.45*ny) for x,y,nx,ny in rows]
    lap=sum(math.hypot(points[(i+1)%len(points)][0]-x,points[(i+1)%len(points)][1]-y) for i,(x,y) in enumerate(points))
    assert len(points)==10016 and abs(length-100)<1e-6
    assert abs(lap-(100-2*math.pi*.45))<.002
    assert min(math.hypot(x,y-.45) for x,y in points)<.011
    return points,lap,longest,[(x,y) for x,y,_,_ in rows]

def build(hw,track,out,lighting='normal'):
    if lighting not in ('normal','bright','dark','mixed'):raise ValueError('invalid lighting')
    if revision(hw)!=HARDWARE_SHA or revision(track)!=MAP_SHA:raise ValueError('pinned revision mismatch')
    for script in ('generate_integrated_model.py','generate_hardware_variants.py','generate_wishbone.py','generate_full_hardware.py','generate_physics_drive.py'):
        subprocess.run([sys.executable,str(hw/'scripts'/script)],cwd=hw,check=True)
    folder=track/'gazebo_track_3lane'
    subprocess.run([sys.executable,str(folder/'generate_meshes.py')],check=True)
    points,lap,longest,center=lane_geometry(folder)
    tree=E.parse(hw/'worlds/physics_fixed_arm_bench.sdf');world=tree.find('world')
    old=world.find("model[@name='ground']");car=world.find("model[@name='tt02_bumperless']")
    if old is None or car is None:raise ValueError('missing original ground/vehicle')
    road=E.parse(folder/'models/track_3lane_100m/model.sdf').find('model');road.set('name','ground')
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
    scene=world.find('scene')
    if scene is None:scene=E.SubElement(world,'scene')
    for tag in ('ambient','background','shadows'):
        for e in scene.findall(tag):scene.remove(e)
        scene.append(copy.deepcopy(lighting_world.find('scene/'+tag)))
    for e in world.findall('light'):world.remove(e)
    for e in lighting_world.findall('light'):world.append(copy.deepcopy(e))
    spawn=[0.,.45,.0355,0.,0.,0.];put(car,'pose',' '.join(map(str,spawn))).attrib.clear()
    base=car.find("link[@name='base_link']");old=base.find("sensor[@name='front_camera']")
    sensor=copy.deepcopy(E.parse(ROOT/'worlds/camera_fixture.sdf').find("world/model[@name='camera_fixture']/link/sensor"))
    sensor.set('name','front_camera');put(sensor,'pose',old.findtext('pose'));base.remove(old)
    for link in car.findall('link'):
        for e in link.findall('sensor'):
            if e.get('type') in ('gpu_lidar','ray','gpu_ray'):link.remove(e)
    base.append(sensor)
    assert sum(float(l.findtext('inertial/mass')) for l in car.findall('link'))>2.999999
    assert any(p.get('filename')=='libtt02_drive.so' for p in car.findall('plugin'))
    out.mkdir(parents=True,exist_ok=True)
    E.indent(tree);tree.write(out/'moving_oval.sdf',encoding='utf-8',xml_declaration=True)
    # Evaluation-only reference; controller never reads lane_reference.csv.
    with (out/'lane_reference.csv').open('w') as f:
        writer=csv.writer(f);writer.writerow(['x','y']);writer.writerows(points)
    with (out/'road_center_reference.csv').open('w') as f:
        writer=csv.writer(f);writer.writerow(['x','y']);writer.writerows(center)
    meta=dict(hardware_sha=HARDWARE_SHA,camera_sha=revision(ROOT.parent),map_sha=MAP_SHA,
              world=world.get('name'),height_m=.30,pitch_deg=39.,camera_x_m=.1285,
              self_exclusion_m=[.27,.16],mode='MOVING_EXPERIMENTAL',
              fixed_mount_assumption=True,dynamic_occlusion_certified=False,lane=1,
              track=dict(name='track_3lane_100m',lighting=lighting,center_length_m=100.,
                         lane_offset_m=.45,lap_length_m=lap,longest_straight_m=longest),
              spawn_pose=spawn)
    (out/'mount.json').write_text(json.dumps(meta,indent=2));print(json.dumps(meta,indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('hardware',type=Path);p.add_argument('track',type=Path);p.add_argument('out',type=Path);p.add_argument('--lighting',choices=('normal','bright','dark','mixed'),default='normal');a=p.parse_args()
    build(a.hardware.resolve(),a.track.resolve(),a.out.resolve(),a.lighting)
