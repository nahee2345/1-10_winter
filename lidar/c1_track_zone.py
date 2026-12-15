"""Yellow-boundary-aware race perception and independent collision guard.

Boundaries MUST come from current measured perception, not a map or simulator
truth. All coordinates in the same metric frame. No extrapolation beyond the
observed ends. Outside observations are excluded from race obstacle counts,
not from the independent collision guard. This module never authorizes motion.
"""
from dataclasses import dataclass,asdict
from math import hypot,isfinite
from c1_tracking import Track, Knot, assess, dense_path, xy, MAX_SCAN_AGE
from c1_core import FRONT_EXTENT, REAR_EXTENT, CAR_WIDTH

BOUNDARY_MAX_AGE=.10
BOUNDARY_MARGIN=.10
Point=tuple[float,float]

@dataclass(frozen=True)
class Zone:
    stamp:float
    left:tuple[Point,...]   # corresponding forward direction
    right:tuple[Point,...]  # corresponding forward direction
    frame:str
    observed:bool=True

def dist(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]
    d=dx*dx+dy*dy
    t=0. if d==0 else max(0.,min(1.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/d))
    return hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)

def segments(points):
    return list(zip(points,points[1:]))

def orient(a,b,c):
    return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])

def intersects(a,b,c,d):
    e=1e-9
    if max(a[0],b[0])+e<min(c[0],d[0]) or max(c[0],d[0])+e<min(a[0],b[0]):return False
    if max(a[1],b[1])+e<min(c[1],d[1]) or max(c[1],d[1])+e<min(a[1],b[1]):return False
    return orient(a,b,c)*orient(a,b,d)<=e and orient(c,d,a)*orient(c,d,b)<=e

def polygon(zone,now,frame):
    if (not zone or not zone.observed or zone.frame!=frame or
        not isfinite(zone.stamp) or not 0<=now-zone.stamp<=BOUNDARY_MAX_AGE):
        return None
    l,r=zone.left,zone.right
    if not 2<=len(l)<=512 or not 2<=len(r)<=512:return None
    if any(len(p)!=2 or not all(map(isfinite,p)) for p in (*l,*r)):return None
    poly=tuple(l)+tuple(reversed(r))
    es=segments(poly+(poly[0],))
    if any(hypot(a[0]-b[0],a[1]-b[1])<1e-6 for a,b in es):return None
    area=sum(a[0]*b[1]-a[1]*b[0] for a,b in es)/2
    if abs(area)<.02:return None
    for i,(a,b) in enumerate(es):
        for j in range(i+2,len(es)):
            if i==0 and j==len(es)-1:continue
            if intersects(a,b,*es[j]):return None
    return poly

def contains(p,poly):
    x,y=p
    hit=False
    for a,b in segments(poly+(poly[0],)):
        if dist(p,a,b)<1e-8:return True
        if (a[1]>y)!=(b[1]>y) and x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:
            hit=not hit
    return hit

def classify(points,zone,poly,margin=BOUNDARY_MARGIN):
    """Membership of measured surfaces, NOT the entire hidden object.
    Return OUTSIDE_OBSERVED only when all observed points lie beyond a
    lateral yellow boundary, not beyond unobserved longitudinal ends.
    """
    if poly is None or not points:return 'UNKNOWN'
    if any(contains(p,poly) for p in points):return 'INSIDE_OR_CROSSING'
    # A cluster segment crossing the zone also counts, even with sparse endpoints.
    es=segments(poly+(poly[0],))
    if any(intersects(a,b,c,d) for a,b in segments(points) for c,d in es):
        return 'INSIDE_OR_CROSSING'
    sides=segments(zone.left)+segments(zone.right)
    caps=[(zone.left[0],zone.right[0]),(zone.left[-1],zone.right[-1])]
    for p in points:
        side=min(dist(p,a,b) for a,b in sides)
        cap=min(dist(p,a,b) for a,b in caps)
        if side<=margin:return 'BOUNDARY_UNCERTAIN'
        if cap<=side+margin:return 'UNKNOWN'
    return 'OUTSIDE_OBSERVED'

def label_report(report,zone,frame='rear_axle'):
    """Preserve raw objects and safety risk. Only separate racing targets."""
    now=report['stamp']
    poly=polygon(zone,now,frame)
    objects=[]
    for o in report['objects']:
        membership=classify(o['points_m'],zone,poly)
        # Missing tracks / apparent inward motion are still safety candidates.
        if membership=='OUTSIDE_OBSERVED' and not o['fresh']:membership='UNKNOWN'
        objects.append(dict(o,track_membership=membership,
                            race_obstacle=membership!='OUTSIDE_OBSERVED'))
    return dict(report,objects=objects,boundary_valid=poly is not None,
                race_obstacles=[o for o in objects if o['race_obstacle']],
                outside_observations=[o for o in objects if not o['race_obstacle']])

def evaluate(tracks,zone,paths,now,scan_stamp,frame='odom'):
    """Evaluate all timed path candidates, including crossing/outer targets.
    Odom-compensated tracks and paths required. No apparent ego-axis
    velocities here. Missing geometry/coverage never means clear.
    paths: dict with 'follow' and optionally 'left', 'right', 'return'.
    """
    if 'follow' not in paths:raise ValueError('follow path required')
    poly=polygon(zone,now,frame)
    results={}
    for name,knots in paths.items():
        samples=dense_path(knots)
        # Require padded vehicle footprint in observed polygon. Corners and
        # edge intersections checked (concave corners must not cut the boundary).
        bounded=poly is not None
        if bounded:
            edges=segments(poly+(poly[0],))
            for _,p,_ in samples:
                pad=.045
                corners=[xy(p,x,y) for x,y in
                         [(-REAR_EXTENT-pad,-CAR_WIDTH/2-pad),
                          (FRONT_EXTENT+pad,-CAR_WIDTH/2-pad),
                          (FRONT_EXTENT+pad,CAR_WIDTH/2+pad),
                          (-REAR_EXTENT-pad,CAR_WIDTH/2+pad)]]
                if (not all(contains(c,poly) for c in corners) or
                    any(intersects(a,b,c,d) for a,b in segments(tuple(corners)+(corners[0],)) for c,d in edges)):
                    bounded=False;break
        h=assess(tracks,knots,now,scan_stamp)
        results[name]=dict(asdict(h),within_observed_boundary=bounded,
                           candidate_status=('BLOCKED' if h.ttc_s is not None
                                             else 'UNVERIFIED'),
                           lane_change_allowed=False)
    follow=results['follow']
    candidates=[name for name,v in results.items() if name!='follow'
                and v['within_observed_boundary'] and v['candidate_status']=='UNVERIFIED'
                and v['state']!='STALE']
    return dict(boundary_valid=poly is not None,paths=results,
                avoidance_needed=follow['ttc_s'] is not None,
                alternatives_to_verify=candidates if follow['ttc_s'] is not None else [],
                overtake_allowed=False)

def self_test():
    from c1_tracking import Pose
    z=Zone(1.,((-1.,.7),(5.,.7)),((-1.,-.7),(5.,-.7)),'odom')
    p=polygon(z,1.,'odom')
    assert p is not None
    assert classify([(2.,0.)],z,p)=='INSIDE_OR_CROSSING'
    assert classify([(2.,.23)],z,p)=='INSIDE_OR_CROSSING'
    assert classify([(2.,.65),(2.,.8)],z,p)=='INSIDE_OR_CROSSING'
    assert classify([(2.,.75)],z,p)=='BOUNDARY_UNCERTAIN'
    assert classify([(2.,1.2)],z,p)=='OUTSIDE_OBSERVED'
    assert classify([(5.4,0.)],z,p)=='UNKNOWN'
    assert polygon(z,1.2,'odom') is None
    assert polygon(z,1.,'rear_axle') is None
    def tr(i,x,y,v):
        return Track(i,((x,y),),(x,y),1.,v,3)
    follow=[Knot(0.,Pose(0.,0.,0.)),Knot(2.,Pose(4.,0.,0.))]
    left=[Knot(0.,Pose(0.,0.,0.)),Knot(.8,Pose(1.,.4,0.)),Knot(2.,Pose(4.,.4,0.))]
    r=evaluate([tr(1,1.8,0.,(0.,0.)),tr(2,2.,.4,(0.,0.))],
               z,{'follow':follow,'left':left},1.,1.)
    assert r['avoidance_needed'] and r['paths']['left']['candidate_status']=='BLOCKED'
    assert not r['overtake_allowed']
    r=evaluate([tr(3,1.2,1.2,(0.,-2.))],z,{'follow':follow},1.,1.)
    assert r['avoidance_needed'] # external object moving into the path
    r=evaluate([tr(4,1.2,1.2,(0.,0.))],z,{'follow':follow},1.,1.)
    assert not r['avoidance_needed'] # stationary spectator outside
    assert not r['overtake_allowed']
    print('C1 yellow boundary and all-object path checks passed')
if __name__=='__main__':self_test()
