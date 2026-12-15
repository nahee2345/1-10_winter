"""Front C1 V2: uncertainty-aware object envelopes and motion hypotheses.
Pure Python, no camera/ROS/map/ground truth. Tracks and timed paths must share
an odometry frame; apparent moving-ego tracks must NOT be passed to predict.
This is a diagnostic risk layer, not a maneuver authorization.
"""
from dataclasses import dataclass
from math import hypot, sin, cos, atan2, pi, isfinite, sqrt
from functools import lru_cache
from c1_tracking import Pose, Track, dense_path, xy, MAX_SCAN_AGE
from c1_core import FRONT_EXTENT, REAR_EXTENT, CAR_WIDTH

LENGTH=.497
WIDTH=.189
MAX_OBJECT_SPEED=7.0
MAX_AGE=.6
BASE_MARGIN=.045

@dataclass(frozen=True)
class Box:
    x:float
    y:float
    yaw:float
    half_l:float
    half_w:float

@lru_cache(maxsize=4096)
def axes(yaw):
    return ((cos(yaw),sin(yaw)),(-sin(yaw),cos(yaw)))

def dot(a,b):return a[0]*b[0]+a[1]*b[1]

def overlap(a,b):
    """Separating-axis test, touching counts as overlap."""
    d=(b.x-a.x,b.y-a.y)
    # Circumscribed-circle rejection is exact as a broad phase; SAT unchanged.
    rr=hypot(a.half_l,a.half_w)+hypot(b.half_l,b.half_w)+1e-8
    if d[0]*d[0]+d[1]*d[1]>rr*rr:return False
    aa,bb=axes(a.yaw),axes(b.yaw)
    for u in (*aa,*bb):
        ar=a.half_l*abs(dot(u,aa[0]))+a.half_w*abs(dot(u,aa[1]))
        br=b.half_l*abs(dot(u,bb[0]))+b.half_w*abs(dot(u,bb[1]))
        if abs(dot(d,u))>ar+br+1e-9:return False
    return True

def surface_box(points,yaw,pad=.025):
    u,v=axes(yaw)
    xx=[dot(p,u) for p in points];yy=[dot(p,v) for p in points]
    cx=(min(xx)+max(xx))/2;cy=(min(yy)+max(yy))/2
    return Box(cx*u[0]+cy*v[0],cx*u[1]+cy*v[1],yaw,
               (max(xx)-min(xx))/2+pad,(max(yy)-min(yy))/2+pad)

@lru_cache(maxsize=512)
def envelope_candidates(track):
    """Observed box + possible similar-vehicle boxes, not a known full shape.
    For each heading, cover center ranges consistent with all measured points.
    A single hit is never discarded. Unknown objects may be larger than TT02.
    """
    pts=track.points
    if not pts or any(not all(map(isfinite,p)) for p in pts):
        raise ValueError('invalid track points')
    cx,cy=track.center
    xx=sum((x-cx)**2 for x,y in pts);yy=sum((y-cy)**2 for x,y in pts)
    xy_=sum((x-cx)*(y-cy) for x,y in pts)
    angle=.5*atan2(2*xy_,xx-yy)
    nominal=surface_box(pts,angle)
    # Sample orientations every 15 degrees; include measured principal axis.
    yaws=[i*pi/12 for i in range(12)]+[angle,angle+pi/2]
    if track.velocity and hypot(*track.velocity)>.15:
        yaws.append(atan2(track.velocity[1],track.velocity[0]))
    possible=[]
    for yaw in yaws:
        u,v=axes(yaw)
        xs=[dot(p,u) for p in pts];ys=[dot(p,v) for p in pts]
        if max(xs)-min(xs)>LENGTH+.05 or max(ys)-min(ys)>WIDTH+.05:continue
        # Union envelope of all feasible car centers in this orientation.
        # Expanded half extents conservatively account for unsampled headings.
        a,b=min(xs),max(xs);c,d=min(ys),max(ys)
        cx=(a+b)/2;cy=(c+d)/2
        possible.append(Box(cx*u[0]+cy*v[0],cx*u[1]+cy*v[1],yaw,
                            max((b-a)/2,LENGTH-(b-a)/2)+.05,
                            max((d-c)/2,WIDTH-(d-c)/2)+.05))
    return nominal,tuple(possible)

def stopping_distance(speed,reaction=.25,decel=2.,margin=.05):
    if not all(map(isfinite,(speed,reaction,decel,margin))) or min(speed,reaction,margin)<0 or decel<=0:
        raise ValueError('invalid stopping parameters')
    return speed*reaction+speed*speed/(2*decel)+margin

def speed_cap(gap,reaction=.25,decel=2.,margin=.05):
    if not all(map(isfinite,(gap,reaction,decel,margin))) or min(gap,reaction,margin)<0 or decel<=0:
        raise ValueError('invalid stopping parameters')
    return max(0.,sqrt((reaction*decel)**2+2*decel*max(0.,gap-margin))-reaction*decel)

def motion(track,t):
    """Constant velocity, braking, acceleration and lateral shift hypotheses.
    No lane assumption. Unknown velocity produces a growing uncertainty bound.
    All values provisional; abrupt changes outside the model are possible.
    """
    if track.velocity is None:
        return [('UNKNOWN_VELOCITY',0.,0.,MAX_OBJECT_SPEED*t)]
    vx,vy=track.velocity;speed=hypot(vx,vy)
    if speed>MAX_OBJECT_SPEED:return [('UNKNOWN_VELOCITY',0.,0.,min(1.5,MAX_OBJECT_SPEED*t))]
    yaw=atan2(vy,vx) if speed>.1 else 0.
    u,v=axes(yaw)
    out=[('CONSTANT',vx*t,vy*t,.03+.05*t)]
    # Braking to zero, not reversing.
    tb=min(t,speed/3.) if speed>0 else 0.
    brake=speed*tb-1.5*tb*tb
    out.append(('BRAKE',u[0]*brake,u[1]*brake,.06+.06*t))
    ta=min(t,max(0.,(MAX_OBJECT_SPEED-speed)/2.))
    accel=speed*ta+ta*ta+min(MAX_OBJECT_SPEED,speed+2*ta)*(t-ta)
    out.append(('ACCEL',u[0]*accel,u[1]*accel,.06+.06*t))
    # lateral shift reaches nominal lane spacing; use both directions
    for sign in (-1,1):
        shift=sign*min(.45,1.0*t*t)
        out.append(('SHIFT_LEFT' if sign>0 else 'SHIFT_RIGHT',
                    vx*t+shift*v[0],vy*t+shift*v[1],.06+.08*t))
    return out

def ego_box(p,pad):
    center=(FRONT_EXTENT-REAR_EXTENT)/2
    x,y=xy(p,center,0.)
    return Box(x,y,p.yaw,(FRONT_EXTENT+REAR_EXTENT)/2+pad,CAR_WIDTH/2+pad)

def moved(b,dx,dy,pad):
    return Box(b.x+dx,b.y+dy,b.yaw,b.half_l+pad,b.half_w+pad)

def shape_radius(center,boxes):
    """Circle enclosing every oriented box, centered at track centroid."""
    return max(hypot(b.x-center[0],b.y-center[1])+hypot(b.half_l,b.half_w) for b in boxes)

def broad_possible(ego,cx,cy,radius,pad):
    # Adding pad to both half-extents increases circle radius by <=sqrt(2)*pad.
    rr=hypot(ego.half_l,ego.half_w)+radius+1.4142135623730951*pad+1e-8
    return (ego.x-cx)**2+(ego.y-cy)**2<=rr*rr

def predict(tracks,knots,now,scan_stamp,*,ego_speed=0.,frame='odom'):
    if frame!='odom':raise ValueError('requires ego-motion compensated odom tracks')
    if not all(map(isfinite,(now,scan_stamp,ego_speed))) or ego_speed<0:
        raise ValueError('invalid evaluation state')
    if not 0<=now-scan_stamp<=MAX_SCAN_AGE:
        return dict(state='STALE',nominal_ttc_s=None,possible_ttc_s=None,
                    overtake_allowed=False,visibility_verified=False)
    samples=[(t,ego_box(p,BASE_MARGIN+.01*ego_speed+.01*t),d) for t,p,d in dense_path(knots)]
    nominal_hit=possible_hit=None
    details=[]
    for tr in tracks:
        age=now-tr.stamp
        if not 0<=age<=MAX_AGE:continue
        observed,boxes=envelope_candidates(tr)
        # Unclassified objects retain observed envelope even if no TT02 fit.
        boxes=(observed,)+boxes
        radius=shape_radius(tr.center,boxes)
        n_hit=p_hit=None;mode=None
        for future,ego,dist in samples:
            elapsed=age+future
            motions=motion(tr,elapsed)
            _,dx,dy,unc=motions[0]
            if (tr.velocity is not None and hypot(*tr.velocity)<=MAX_OBJECT_SPEED) or future==0:
                if n_hit is None and overlap(ego,moved(observed,dx,dy,.02+age*.1)):
                    n_hit=future
            if p_hit is None:
                for name,dx,dy,unc in motions:
                    if (broad_possible(ego,tr.center[0]+dx,tr.center[1]+dy,radius,unc)
                            and any(overlap(ego,moved(b,dx,dy,unc)) for b in boxes)):
                        p_hit=future;mode=name;break
            if n_hit is not None and p_hit is not None:break
        if n_hit is not None:nominal_hit=n_hit if nominal_hit is None else min(nominal_hit,n_hit)
        if p_hit is not None:possible_hit=p_hit if possible_hit is None else min(possible_hit,p_hit)
        details.append(dict(id=tr.id,nominal_ttc_s=n_hit,possible_ttc_s=p_hit,hypothesis=mode,
                            observed_box=observed.__dict__,shape_candidates=len(boxes),age_s=age))
    return dict(state='NOMINAL_CONFLICT' if nominal_hit is not None else 'POSSIBLE_CONFLICT' if possible_hit is not None else 'UNKNOWN',
                nominal_ttc_s=nominal_hit,possible_ttc_s=possible_hit,objects=details,
                stopping_distance_m=stopping_distance(ego_speed),
                overtake_allowed=False,visibility_verified=False)

def self_test():
    from c1_tracking import Knot
    assert overlap(Box(0,0,0,.25,.1),Box(.4,0,pi/4,.25,.1))
    assert not overlap(Box(0,0,0,.25,.1),Box(0,.45,0,.25,.1))
    assert abs(stopping_distance(3.,.2,2.,0.)-2.85)<1e-9
    assert abs(speed_cap(2.85,.2,2.,0.)-3.)<1e-9
    p=[Knot(0.,Pose(0.,0.,0.)),Knot(2.,Pose(4.,0.,0.))]
    t=Track(1,((1.8,-.06),(1.8,.06)),(1.8,0.),0.,(0.,0.),3)
    r=predict([t],p,0.,0.,ego_speed=2.)
    assert r['state']=='NOMINAL_CONFLICT'
    assert r['possible_ttc_s']<=r['nominal_ttc_s']
    assert not r['overtake_allowed']
    # Outside observed surface can be a lateral intrusion hypothesis.
    q=Track(2,((1.5,.5),),(1.5,.5),0.,(0.,0.),3)
    r=predict([q],p,0.,0.)
    assert r['possible_ttc_s'] is not None
    assert r['nominal_ttc_s'] is None
    assert predict([],p,.21,0.)['state']=='STALE'
    assert predict([],p,0.,0.)['state']=='UNKNOWN'
    try:predict([],p,0.,0.,frame='apparent_moving_ego')
    except ValueError:pass
    else:raise AssertionError('wrong frame accepted')
    assert motion(Track(9,((0.,0.),),(0.,0.),0.,None,1),1.)[0][3]>=7.
    print('C1 shape and motion hypothesis checks passed')
if __name__=='__main__':self_test()
