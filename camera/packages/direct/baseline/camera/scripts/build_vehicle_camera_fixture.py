"""Create a stationary, visual-only TT-02 mount test from a pinned hardware generator.
Never modifies hardware sources or feeds evaluation geometry to perception.
"""
import argparse,copy,json,math,subprocess,sys
from pathlib import Path
import xml.etree.ElementTree as E
ROOT=Path(__file__).resolve().parents[1]
HARDWARE_SHA='3a922d8a6eb987205fc04323eb80fa0c35c39833'

def put(parent,tag,value):
    item=parent.find(tag)
    if item is None:item=E.SubElement(parent,tag)
    item.text=str(value)
    return item

def build(hw,out,height,pitch):
    sha=subprocess.check_output(['git','-C',str(hw),'rev-parse','HEAD'],text=True).strip()
    if sha!=HARDWARE_SHA:raise ValueError('hardware revision mismatch: '+sha)
    for script in ('generate_hardware_variants.py','generate_wishbone.py','generate_full_hardware.py'):
        subprocess.run([sys.executable,str(hw/'scripts'/script)],cwd=hw,check=True)
    source=E.parse(hw/'worlds/full_hardware_bench.sdf')
    vehicle=copy.deepcopy(source.find("world/model[@name='tt02_bumperless']"))
    base=vehicle.find("link[@name='base_link']")
    old=base.find("sensor[@name='front_camera']")
    old_pose=list(map(float,old.findtext('pose').split()))
    if old_pose[:2]!=[.1285,0.] or list(map(float,base.findtext('pose').split()))!=[0.]*6:
        raise ValueError('unexpected hardware mount or base origin')
    # Nominal tire contact height, not the original dynamic spawn clearance.
    axle=.0335
    put(vehicle,'pose',f'0 0 {axle} 0 0 0');put(vehicle,'static','true')
    for e in vehicle.findall('plugin')+vehicle.findall('joint'):vehicle.remove(e)
    for link in vehicle.findall('link'):
        for e in link.findall('sensor')+link.findall('collision'):link.remove(e)
    fixture=E.parse(ROOT/'worlds/camera_fixture.sdf');world=fixture.find('world')
    fixture_model=world.find("model[@name='camera_fixture']")
    sensor=copy.deepcopy(fixture_model.find('link/sensor'))
    sensor.set('name','front_camera')
    put(sensor,'pose',f'{old_pose[0]} 0 {height-axle:.9f} 0 {math.radians(pitch):.12f} 0')
    base.append(sensor);world.remove(fixture_model);world.append(vehicle)
    # Generated mesh paths are local, absolute and traceable to hardware checkout.
    for uri in vehicle.findall('.//uri'):
        if uri.text.startswith('model://'):
            p=(hw/'models'/uri.text.removeprefix('model://')).resolve()
            if not p.is_file():raise FileNotFoundError(p)
            uri.text=str(p)
    out.mkdir(parents=True,exist_ok=True)
    E.indent(fixture);fixture.write(out/'vehicle_camera.sdf',encoding='utf-8',xml_declaration=True)
    meta=dict(hardware_sha=sha,camera_sha=subprocess.check_output(['git','-C',str(ROOT.parent),'rev-parse','HEAD'],text=True).strip(),
        height_m=height,pitch_deg=pitch,axle_height_m=axle,base_xyz_m=[.1285,0,height-axle],
        old_sensor_pose=old_pose,old_sensor_width=int(old.findtext('camera/image/width')),
        old_sensor_height=int(old.findtext('camera/image/height')),old_hfov_rad=float(old.findtext('camera/horizontal_fov')),
        width=1920,height=1200,hfov_rad=float(sensor.findtext('camera/horizontal_fov')),sensor_hz=60,
        topic='/camera/sim_ideal',mode='STATIC_VISUAL_ONLY',payload_geometry='NOT_MODELED',
        dynamic_physics_verified=False,actual_lens_calibrated=False)
    (out/'mount.json').write_text(json.dumps(meta,indent=2))
    print(json.dumps(meta,indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('hardware',type=Path);p.add_argument('output',type=Path)
    p.add_argument('--height',type=float,default=.30);p.add_argument('--pitch',type=float,default=39.)
    a=p.parse_args()
    if not .20<=a.height<=.30 or not 25<=a.pitch<=45:raise ValueError('mount outside test envelope')
    build(a.hardware.resolve(),a.output.resolve(),a.height,a.pitch)
