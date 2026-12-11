"""Prepare a moving TT-02 on the original pinned Level 1 road."""
import argparse,copy,importlib.util,json,shutil,subprocess,sys
from pathlib import Path
import xml.etree.ElementTree as E
from build_oval_camera_fixture import HARDWARE_SHA
from build_vehicle_camera_fixture import ROOT,put

def build(hw,out,lane=2,straight=4.,inner_radius=.55):
    if inner_radius not in (.50,.55):raise ValueError('inner radius must be .50 or .55 m')
    if straight not in (4.,15.):raise ValueError('straight must be 4 or 15 m')
    if lane not in (1,2,3):raise ValueError('invalid lane')
    sha=subprocess.check_output(['git','-C',str(hw),'rev-parse','HEAD'],text=True).strip()
    if sha!=HARDWARE_SHA:raise ValueError('hardware revision mismatch')
    for script in ('generate_integrated_model.py','generate_hardware_variants.py','generate_wishbone.py',
                   'generate_full_hardware.py','generate_physics_drive.py','generate_level1_oval.py'):
        subprocess.run([sys.executable,str(hw/'scripts'/script)],cwd=hw,check=True)
    fixture=hw
    custom=straight!=4. or inner_radius!=.55
    if custom:
        fixture=out/'track_fixture'
        (fixture/'worlds').mkdir(parents=True,exist_ok=True)
        shutil.copyfile(hw/'worlds/physics_fixed_arm_bench.sdf',fixture/'worlds/physics_fixed_arm_bench.sdf')
        spec=importlib.util.spec_from_file_location('pinned_oval_generator',hw/'scripts/generate_level1_oval.py')
        generator=importlib.util.module_from_spec(spec);spec.loader.exec_module(generator)
        generator.ROOT=fixture
        generator.STRAIGHT=straight
        generator.WIDTH+=straight-4.
        generator.MID=inner_radius+generator.LANE
        generator.CENTERS=tuple(round(inner_radius+i*generator.LANE,10) for i in range(3))
        generator.INNER=generator.MID-1.5*generator.LANE
        generator.OUTER=generator.MID+1.5*generator.LANE
        generator.BANDS=[(generator.INNER-generator.YELLOW,generator.INNER,(255,225,0)),
            *((r-generator.WHITE/2,r+generator.WHITE/2,(255,255,255)) for r in generator.CENTERS),
            (generator.OUTER,generator.OUTER+generator.YELLOW,(255,225,0))]
        generator.generate('fixed')
    tree=E.parse(fixture/'worlds/level1_oval_3lane_fixed.sdf')
    if custom:
        ground=tree.find("world/model[@name='ground']")
        prefix='model://level1_oval_3lane/'
        for element in ground.iter():
            if element.text and element.text.startswith(prefix):
                element.text=(fixture/'models/level1_oval_3lane'/element.text[len(prefix):]).resolve().as_uri()
    world=tree.find('world');vehicle=world.find("model[@name='tt02_bumperless']")
    track=json.loads((fixture/'results/track_level1/track_report.json').read_text())
    radii=track['lane_center_radii_m']
    if any(abs(r-(inner_radius+i*.45))>1e-9 for i,r in enumerate(radii)) or len(radii)!=3 or track['straight_length_m']!=straight:raise ValueError('unexpected track')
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
    p.add_argument('--straight-m',type=float,choices=[4.,15.],default=4.)
    p.add_argument('--inner-radius-m',type=float,choices=[.50,.55],default=.55)
    a=p.parse_args();build(a.hardware.resolve(),a.out.resolve(),a.lane,a.straight_m,a.inner_radius_m)
