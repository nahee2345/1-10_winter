"""Prepare a moving TT-02 on the original pinned Level 1 road."""
import argparse,copy,json,subprocess,sys
from pathlib import Path
import xml.etree.ElementTree as E
from build_oval_camera_fixture import HARDWARE_SHA
from build_vehicle_camera_fixture import ROOT,put

def build(hw,out,lane=2):
    if lane not in (1,2,3):raise ValueError('invalid lane')
    sha=subprocess.check_output(['git','-C',str(hw),'rev-parse','HEAD'],text=True).strip()
    if sha!=HARDWARE_SHA:raise ValueError('hardware revision mismatch')
    for script in ('generate_integrated_model.py','generate_hardware_variants.py','generate_wishbone.py',
                   'generate_full_hardware.py','generate_physics_drive.py','generate_level1_oval.py'):
        subprocess.run([sys.executable,str(hw/'scripts'/script)],cwd=hw,check=True)
    tree=E.parse(hw/'worlds/level1_oval_3lane_fixed.sdf')
    world=tree.find('world');vehicle=world.find("model[@name='tt02_bumperless']")
    track=json.loads((hw/'results/track_level1/track_report.json').read_text())
    radii=track['lane_center_radii_m']
    if radii!=[.55,1.,1.45] or track['straight_length_m']!=4.:raise ValueError('unexpected track')
    radius=radii[lane-1]
    spawn=list(map(float,vehicle.findtext('pose').split()))
    if spawn!=[0.,-1.,.0355,0.,0.,0.]:raise ValueError('unexpected original spawn')
    spawn[1]=-radius
    put(vehicle,'pose',' '.join(map(str,spawn)))
    base=vehicle.find("link[@name='base_link']");old=base.find("sensor[@name='front_camera']")
    pose=old.findtext('pose')
    if not any(p.get('filename')=='libtt02_drive.so' for p in vehicle.findall('plugin')):
        raise ValueError('missing original torque controller')
    sensor=copy.deepcopy(E.parse(ROOT/'worlds/camera_fixture.sdf').find("world/model[@name='camera_fixture']/link/sensor"))
    sensor.set('name','front_camera');put(sensor,'pose',pose)
    # Preserve dynamics, joints, masses, collisions, track, and original mount.
    # Other imaging/ranging sensors are not needed for camera-only testing.
    base.remove(old)
    for link in vehicle.findall('link'):
        for e in link.findall('sensor'):
            if e.get('type') in ('gpu_'+'li'+'dar','ray','gpu_ray'):link.remove(e)
    base.append(sensor)
    out.mkdir(parents=True,exist_ok=True)
    E.indent(tree);tree.write(out/'moving_oval.sdf',encoding='utf-8',xml_declaration=True)
    meta=dict(hardware_sha=sha,camera_sha=subprocess.check_output(['git','-C',str(ROOT.parent),'rev-parse','HEAD'],text=True).strip(),
              world=world.get('name'),height_m=.30,pitch_deg=39.,camera_x_m=.1285,
              self_exclusion_m=[.27,.16],mode='MOVING_EXPERIMENTAL',
              fixed_mount_assumption=True,dynamic_occlusion_certified=False,
              track=track,lane=lane,lane_radius_m=radius,spawn_pose=spawn)
    (out/'mount.json').write_text(json.dumps(meta,indent=2))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('hardware',type=Path);p.add_argument('out',type=Path)
    p.add_argument('--lane',type=int,choices=[1,2,3],default=2)
    a=p.parse_args();build(a.hardware.resolve(),a.out.resolve(),a.lane)
