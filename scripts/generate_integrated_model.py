#!/usr/bin/env python3
"""Integration candidate; preserves Stage 1 evidence and uses provisional sensor/drive settings."""
import subprocess, sys, math
from pathlib import Path
import xml.etree.ElementTree as E
ROOT = Path(__file__).resolve().parents[1]
subprocess.run([sys.executable, str(ROOT/'scripts/generate_model.py')], check=True)
def add(p, tag, value=None, **attrs):
    e=E.SubElement(p,tag,attrs)
    if value is not None: e.text=str(value)
    return e
def integrate(m):
    # Native Ackermann controller; actual joint response must be measured.
    p=add(m,'plugin',filename='gz-sim-ackermann-steering-system',name='gz::sim::systems::AckermannSteering')
    for side in ('left','right'):
        for axle in ('front','rear'):
            add(p,side+'_joint',axle+'_'+side+'_spin')
        add(p,side+'_steering_joint','front_'+side+'_steer')
    for k,v in dict(wheel_base=.257,wheel_separation=.162,kingpin_width=.162,wheel_radius=.0335,steering_limit=math.atan(.257/(.257/math.tan(math.radians(28))-.162/2)),topic='/hardware/cmd_vel',odom_topic='/hardware/wheel_odometry',tf_topic='/hardware/wheel_tf').items(): add(p,k,v)
    # Separate public wheel encoder stream from evaluation-only joint telemetry.
    enc=add(m,'plugin',filename='gz-sim-joint-state-publisher-system',name='gz::sim::systems::JointStatePublisher')
    add(enc,'topic','/hardware/encoders')
    for axle in ('front','rear'):
        for side in ('left','right'):
            add(enc,'joint_name',axle+'_'+side+'_spin')
    b=m.find("link[@name='base_link']")
    c=add(b,'sensor',name='front_camera',type='camera')
    add(c,'pose',f'0.1285 0 0.2665 0 {math.radians(39)} 0')
    add(c,'always_on','true');add(c,'update_rate',60);add(c,'topic','/hardware/camera/image')
    cam=add(c,'camera');add(cam,'horizontal_fov',math.radians(120))
    im=add(cam,'image');add(im,'width',640);add(im,'height',360);add(im,'format','R8G8B8')
    clip=add(cam,'clip');add(clip,'near',.03);add(clip,'far',10)
    # Ideal optical baseline; distortion calibration is not yet established.
    s=add(b,'sensor',name='lidar',type='gpu_lidar')
    add(s,'pose','0.145 0 0.09 0 0 0');add(s,'always_on','true');add(s,'update_rate',10);add(s,'topic','/hardware/scan')
    lidar=add(s,'lidar');h=add(add(lidar,'scan'),'horizontal')
    for k,v in dict(samples=720,resolution=1,min_angle=-math.pi,max_angle=math.pi).items():add(h,k,v)
    r=add(lidar,'range')
    for k,v in dict(min=.05,max=12,resolution=.01).items():add(r,k,v)
    return m
for src,dst in [('models/tt02_bumperless/model.sdf','models/tt02_bumperless/integrated.sdf'),('worlds/bench.sdf','worlds/integrated_bench.sdf')]:
    tree=E.parse(ROOT/src)
    m=tree.find('model') if src.startswith('models') else tree.find("world/model[@name='tt02_bumperless']")
    integrate(m)
    if dst.startswith('worlds'):
        for plane in tree.findall('.//geometry/plane/size'):
            plane.text='40 40'
        boxes=tree.findall(".//world/model[@name='ground']//geometry/box/size")
        assert boxes, 'integration ground geometry missing'
        for box in boxes:
            dims=box.text.split(); box.text='40 40 '+dims[2]
        assert all(b.text.split()[:2]==['40','40'] for b in boxes)
    E.indent(tree);tree.write(ROOT/dst,encoding='utf-8',xml_declaration=True)
print('Integration candidate generated; runtime validation required.')
