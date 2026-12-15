"""Reuse the pinned hardware Level 1 oval without changing its road geometry."""
import argparse,copy,json,math,subprocess,sys
from pathlib import Path
import xml.etree.ElementTree as E
from build_vehicle_camera_fixture import put,ROOT

HARDWARE_SHA='dd78a690162a3a9d5c4615c1078171af5c755e3e'
def station_pose(station):
    # Rear-axle origin on the central lane, heading along its tangent.
    if station=='straight':return (0.,-1.,0.)
    if station=='corner_entry':return (1.8,-1.,0.)
    if station=='corner':
        a=-math.pi/4
        return (2+math.cos(a),math.sin(a),a+math.pi/2)
    raise ValueError('unknown station')

def mount(tree,station,height=.30,pitch=39.):
    world=tree.find('world')
    vehicle=world.find("model[@name='tt02_bumperless']")
    if vehicle is None or world.find("model[@name='ground']") is None:
        raise ValueError('missing original hardware track or vehicle')
    base=vehicle.find("link[@name='base_link']")
    old=base.find("sensor[@name='front_camera']")
    old_pose=list(map(float,old.findtext('pose').split()))
    if old_pose[:2]!=[.1285,0.] or list(map(float,base.findtext('pose').split()))!=[0.]*6:
        raise ValueError('unexpected hardware mount')
    x,y,yaw=station_pose(station);axle=.0335
    put(vehicle,'pose',f'{x:.12f} {y:.12f} {axle} 0 0 {yaw:.12f}')
    put(vehicle,'static','true')
    # Stationary optical test only. Do not run drive/odometry or other sensors.
    for p in vehicle.findall('plugin')+vehicle.findall('joint'):vehicle.remove(p)
    for link in vehicle.findall('link'):
        for e in link.findall('sensor')+link.findall('collision'):link.remove(e)
    sensor=copy.deepcopy(E.parse(ROOT/'worlds/camera_fixture.sdf').find("world/model[@name='camera_fixture']/link/sensor"))
    sensor.set('name','front_camera')
    put(sensor,'pose',f'{old_pose[0]} 0 {height-axle:.9f} 0 {math.radians(pitch):.12f} 0')
    base.append(sensor)
    return dict(height_m=height,pitch_deg=pitch,axle_height_m=axle,base_xyz_m=[.1285,0,height-axle],
        old_sensor_pose=old_pose,station=station,vehicle_pose_m_rad=[x,y,axle,0,0,yaw],
        width=1920,height=1200,hfov_rad=float(sensor.findtext('camera/horizontal_fov')),sensor_hz=60,
        topic='/camera/sim_ideal',mode='STATIC_VISUAL_ONLY',payload_geometry='NOT_MODELED',
        dynamic_physics_verified=False,actual_lens_calibrated=False)

def build(hw,out,station):
    sha=subprocess.check_output(['git','-C',str(hw),'rev-parse','HEAD'],text=True).strip()
    if sha!=HARDWARE_SHA:raise ValueError('hardware revision mismatch: '+sha)
    for script in ('generate_hardware_variants.py','generate_wishbone.py','generate_full_hardware.py','generate_physics_drive.py','generate_level1_oval.py'):
        subprocess.run([sys.executable,str(hw/'scripts'/script)],cwd=hw,check=True)
    source=hw/'worlds/level1_oval_3lane_fixed.sdf'
    track=json.loads((hw/'results/track_level1/track_report.json').read_text())
    if track['variant']!='fixed' or track['lane_width_m']!=.45 or track['straight_length_m']!=4. or track['lane_center_radii_m']!=[.55,1.,1.45]:
        raise ValueError('unexpected original track geometry')
    tree=E.parse(source);ground=tree.find("world/model[@name='ground']")
    before=E.tostring(ground);meta=mount(tree,station)
    if E.tostring(tree.find("world/model[@name='ground']"))!=before:raise RuntimeError('road changed')
    # Preserve the original model:// references; the launch script exports the
    # pinned hardware model resource directory, including its PNG and OBJ.
    out.mkdir(parents=True,exist_ok=True)
    E.indent(tree);tree.write(out/'vehicle_camera.sdf',encoding='utf-8',xml_declaration=True)
    meta.update(hardware_sha=sha,camera_sha=subprocess.check_output(['git','-C',str(ROOT.parent),'rev-parse','HEAD'],text=True).strip(),
                track=track,source_world=str(source),hardware_resource_path=str(hw/'models'),road_unchanged=True)
    (out/'mount.json').write_text(json.dumps(meta,indent=2,ensure_ascii=False))
    print(json.dumps(meta,indent=2,ensure_ascii=False))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('hardware',type=Path);p.add_argument('output',type=Path)
    p.add_argument('--station',choices=['straight','corner_entry','corner'],default='straight')
    a=p.parse_args();build(a.hardware.resolve(),a.output.resolve(),a.station)
