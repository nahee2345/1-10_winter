"""Evaluation-only stationary second TT02; no target data in controller."""
import copy,math
import xml.etree.ElementTree as E

def append_target(world,car,records,case):
    if case not in ('same','adjacent'):raise ValueError('unknown traffic case')
    # A station on the first straight, 5m ahead of the starting rear axle.
    r=min(records,key=lambda q:abs(q[4]-5.)+abs(q[5]))
    if len(r)!=10 or abs(r[4]-5.)>.006 or abs(r[5])>.006 or abs(r[6]-r[4])>.006 or abs(r[7]-r[5]-.45)>.006:
        raise ValueError('fixture must be on two distinct parallel guides')
    x,y=r[4:6] if case=='same' else r[6:8]
    other=copy.deepcopy(car);other.set('name','traffic_1')
    pose=other.find('pose');pose.attrib.clear();pose.text=f'{x} {y} .0335 0 0 0'
    static=other.find('static')
    if static is None:static=E.SubElement(other,'static')
    static.text='true'
    for p in other.findall('plugin'):other.remove(p)
    for l in other.findall('link'):
        for p in l.findall('sensor')+l.findall('plugin'):l.remove(p)
    assert not other.findall('.//sensor') and not other.findall('.//plugin')
    if world.find("model[@name='traffic_1']") is not None:raise ValueError('duplicate target')
    world.append(other)
    return dict(case=case,target_name='traffic_1',target_count=1,target_static=True,
                rear_axle_pose=[x,y,.0335,0.,0.,0.],front_extent_m=.377,rear_extent_m=.12,half_width_m=.0945,
                scope='stationary full TT02 visual/collision fixture; evaluation only')
