"""Static checks for current hardware + C1 candidate; not dynamic clearance proof."""
import argparse,json,math
from pathlib import Path
import xml.etree.ElementTree as E
p=argparse.ArgumentParser();p.add_argument('--rolling',action='store_true');args=p.parse_args()
paths=['models/tt02_bumperless/integrated.sdf']+[f'worlds/{n}.sdf' for n in (
    'integrated_bench','compliant_bench','torque_bench','wishbone_bench','full_hardware_bench',
    'physics_drive_bench','physics_fixed_arm_bench','physics_torque_bench','physics_full_duty_bench')]
report=[]
for path in paths:
    root=E.parse(path).getroot()
    m=root.find('model') if path.startswith('models/') else root.find("world/model[@name='tt02_bumperless']")
    assert m is not None,path
    base=m.find("link[@name='base_link']")
    sensors=[s for l in m.findall('link') for s in l.findall('sensor') if s.get('type') in ('gpu_lidar','gpu_ray','ray')]
    assert len(sensors)==1 and sensors[0].get('name')=='rplidar_c1',path
    s=sensors[0];x,y,z,*_=map(float,s.findtext('pose').split())
    assert abs(x-.225)<1e-9 and y==0 and abs(z+.0335-.1048)<1e-9,path
    assert s.findtext('topic')==('/lidar/c1/snapshot' if args.rolling else '/lidar/c1/scan')
    assert int(s.findtext('update_rate'))==(100 if args.rolling else 10)
    h=s.find('lidar/scan/horizontal');n=int(h.findtext('samples'))
    assert n==(1000 if args.rolling else 500)
    assert abs(float(h.findtext('max_angle'))-float(h.findtext('min_angle'))+2*math.pi/n-2*math.pi)<1e-8
    assert all(abs(float(s.findtext('lidar/range/'+k))-v)<1e-9 for k,v in [('min',.05),('max',12.)])
    assert base.find("visual[@name='c1_base_visual']") is not None
    assert base.find("collision[@name='c1_plate_collision']") is not None
    assert base.find("visual[@name='proxy_jetson_visual']") is not None
    camera=base.find("sensor[@name='front_camera']")
    assert camera is not None and camera.findtext('update_rate')=='60'
    assert camera.findtext('topic')=='/hardware/camera/image'
    assert base.find("visual[@name='proxy_camera_visual']") is None # no camera inside opaque proxy
    mass=sum(float(l.findtext('inertial/mass')) for l in m.findall('link'))
    assert abs(mass-3)<1e-6,(path,mass)
    assert len([j for j in m.findall('joint') if j.get('name','').endswith('_spin')])==4
    assert len([j for j in m.findall('joint') if j.get('name','').endswith('_steer')])==2
    if 'physics_' in path:assert any(p.get('name')=='tt02::Drive' for p in m.findall('plugin'))
    report.append(dict(path=path,mass_kg=mass,scan_topic=s.findtext('topic'),samples=n))
Path('results/c1_hardware_check.json').write_text(json.dumps(report,indent=2))
print(json.dumps(dict(variants=len(report),mode='rolling' if args.rolling else 'ideal',status='PASS')))
