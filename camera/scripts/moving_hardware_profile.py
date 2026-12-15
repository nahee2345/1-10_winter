"""Pinned moving-test hardware profiles; no changes to source hardware."""
import math,os
from build_oval_camera_fixture import HARDWARE_SHA
C1_SHA='c94ae0dd0a19e7a92e4f2e7bc1ce53b9365d9af7'
def profile():
    name=os.environ.get('TT02_VEHICLE_PROFILE','legacy')
    if name not in ('legacy','c1'):raise ValueError('invalid moving vehicle profile')
    return name
def hardware_sha():
    return C1_SHA if profile()=='c1' else HARDWARE_SHA
def configure_ranging(model):
    sensors=[(l,s) for l in model.findall('link') for s in l.findall('sensor') if s.get('type') in ('gpu_lidar','ray','gpu_ray')]
    if profile()=='legacy':
        for l,s in sensors:l.remove(s)
        return dict(vehicle_profile='legacy',lidar_enabled=False,lidar_control_enabled=False)
    if len(sensors)!=1:raise ValueError('C1 hardware requires exactly one ranging sensor')
    l,s=sensors[0]
    if l.get('name')!='base_link' or s.get('name')!='rplidar_c1' or s.get('type')!='gpu_lidar':raise ValueError('unexpected C1 sensor')
    xyz=list(map(float,s.findtext('pose').split()))
    if len(xyz)!=6 or any(abs(v-r)>1e-8 for v,r in zip(xyz,(.225,0.,.0713,0.,0.,0.))):raise ValueError('unexpected C1 mount')
    for key,value in [('topic','/lidar/c1/scan'),('update_rate','10'),('lidar/scan/horizontal/samples','500')]:
        if s.findtext(key)!=value:raise ValueError('unexpected C1 '+key)
    for key,value in [('min',.05),('max',12.)]:
        if abs(float(s.findtext('lidar/range/'+key))-value)>1e-8:raise ValueError('unexpected C1 range')
    if l.find("visual[@name='c1_base_visual']") is None or l.find("collision[@name='c1_plate_collision']") is None or l.find("visual[@name='proxy_jetson_visual']") is None:raise ValueError('missing physical mount or occlusion proxy')
    mass=sum(float(q.findtext('inertial/mass')) for q in model.findall('link'))
    if abs(mass-3)>1e-6:raise ValueError('C1 total mass differs from 3kg')
    return dict(vehicle_profile='c1',lidar_enabled=True,lidar_control_enabled=False,
        lidar_topic='/lidar/c1/scan',lidar_mount_rear_axle_m=xyz[:3],lidar_nominal_ground_height_m=.1048,
        lidar_nominal_hz=10,lidar_samples=500,lidar_range_m=[.05,12.],lidar_simulation='ideal_instantaneous_gpu_scan',
        hardware_mass_kg=mass,lidar_occlusion_certified=False)
