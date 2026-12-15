"""Stationary reuse of original lidar traffic_1 model; evaluation only."""
import math
from lidar_traffic_original import target,TARGETS
SOURCE_SHA="0328dcf92a0884a2efe62e1c8d35a56d92f332f8"

def append_target(world,car,records,case):
    if case not in ('same','adjacent'):raise ValueError('unknown traffic case')
    # A station on the first straight, 5m ahead of the starting rear axle.
    r=min(records,key=lambda q:abs(q[4]-5.)+abs(q[5]))
    if len(r)!=10 or not all(map(math.isfinite,r)) or abs(r[4]-5.)>.006 or abs(r[5])>.006:
        raise ValueError('fixture must be on the initial straight')
    # The variable map keeps three guide slots even where two coincide.
    # Select a physically distinct adjacent guide, not a fixed slot index.
    adjacent=[(r[i],r[i+1]) for i in (6,8)
              if abs(r[i]-r[4])<=.006 and abs(r[i+1]-r[5]-.45)<=.006]
    if not adjacent:raise ValueError('fixture requires distinct adjacent guide at +0.45m')
    x,y=r[4:6] if case=='same' else adjacent[0]
    name,_,original_kmh,color=TARGETS[0]
    if world.find(f"model[@name='{name}']") is not None:raise ValueError('duplicate target')
    # Exact upstream geometry/visual function used by lidar C1 CI. Only
    # placement and stationary test condition differ from moving traffic.
    target(world,name,(x,y,0.),color)
    other=world.find(f"model[@name='{name}']")
    assert other.findtext('static')=='true'
    assert not other.findall('.//sensor') and not other.findall('.//plugin')
    size=tuple(map(float,other.findtext("link/collision[@name='body_collision']/geometry/box/size").split()))
    cx,cy,cz,*_=map(float,other.findtext("link/collision[@name='body_collision']/pose").split())
    if size!=(.5,.25,.3) or (cx,cy,cz)!=(.1285,0.,.15):raise ValueError('upstream traffic geometry mismatch')
    return dict(case=case,target_name=name,target_count=1,target_static=True,
                rear_axle_pose=[x,y,0.,0.,0.,0.],front_extent_m=cx+size[0]/2,rear_extent_m=size[0]/2-cx,half_width_m=size[1]/2,
                target_dimensions_m=list(size),target_source_sha=SOURCE_SHA,target_source_speed_kmh=original_kmh,
                scope='original lidar traffic_1 stationary variant; evaluation only')
