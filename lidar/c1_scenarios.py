"""Synthetic 2-D rectangles at scan height; not Gazebo or physical C1."""
from math import pi,sin,cos,inf
from c1_core import Scan
from c1_perception import Perception
from c1_tracking import Pose, Knot, Track, assess, decode, Tracker

O=Pose(0.,0.,0.)
P=[Knot(0.,O),Knot(2.,Pose(4.,0.,0.))]
def obj(x,y,v):return Track(1,((x,y),),(x,y),0.,v,3)

def raycast(t, cars, mask=()):
    # Cars = (center x, center y, yaw), 497x189 mm rectangle.
    ranges=[]
    for i in range(500):
        a=-pi+i*2*pi/500
        best=inf
        for x,y,yaw in cars:
            c,s=cos(yaw),sin(yaw)
            dx,dy=.225-x,-y
            ox,oy=c*dx+s*dy,-s*dx+c*dy
            ux,uy=cos(a-yaw),sin(a-yaw)
            lo,hi=0.,12.
            for p,v,h in ((ox,ux,.497/2),(oy,uy,.189/2)):
                if abs(v)<1e-9:
                    if abs(p)>h:lo,hi=1.,0.
                else:
                    r1,r2=(-h-p)/v,(h-p)/v
                    lo=max(lo,min(r1,r2));hi=min(hi,max(r1,r2))
            if .05<=lo<=hi:best=min(best,lo)
        ranges.append(best)
    return Scan(ranges,-pi,2*pi/500,t)

def run():
    # Approach a stationary similar vehicle at 2 m/s.
    p=Perception(mask=())
    p.ingest(raycast(0.,[(1.8,0.,0.)]))
    r=p.ingest(raycast(.1,[(1.6,0.,0.)]))
    assert r['risk']=='APPARENT_CONFLICT' and r['nearest_ttc_s']<1.
    # Adjacent lane offset 0.45m; no inferred permission.
    p=Perception(mask=())
    r=p.ingest(raycast(0.,[(1.8,.45,0.)]))
    assert r['risk']=='UNKNOWN' and not r['lane_change_allowed']
    # Identical speed, relative range unchanged.
    p=Perception(mask=())
    p.ingest(raycast(0.,[(1.8,0.,0.)]))
    r=p.ingest(raycast(.1,[(1.8,0.,0.)]))
    assert r['risk']=='UNKNOWN'
    # Rear occlusion: missing returns never free.
    r=Perception().ingest(raycast(0.,[(-1.,0.,0.)]))
    assert r['risk']=='UNKNOWN' and not r['visibility_verified']
    # Fourteen targets distributed around ego; occluded cars need not be visible.
    cars=[(2*cos(i*2*pi/14),2*sin(i*2*pi/14),i*2*pi/14) for i in range(14)]
    r=Perception(mask=()).ingest(raycast(0.,cars))
    assert len(r['objects'])>=8 and not r['lane_change_allowed']
    # Independent odom-compensated / timed-footprint API tests.
    assert assess([obj(1.,0.,(0.,0.))],P,0.,0.).state=='PREDICTED_CONFLICT'
    assert assess([obj(.25,0.,None)],P,0.,0.).ttc_s==0.
    assert assess([obj(1.,.45,(1.5,0.))],P,0.,0.).state=='UNKNOWN'
    assert assess([obj(.8,0.,(2.,0.))],P,0.,0.).speed_cap_mps is None
    assert assess([obj(1.2,.8,(0.,-1.6))],P,0.,0.).state=='PREDICTED_CONFLICT'
    k=[Knot(i/10,Pose(.5*sin(i*pi/20),.5*(1-cos(i*pi/20)),i*pi/20)) for i in range(11)]
    assert assess([obj(.5,.7,(0.,0.))],k,0.,0.).state=='PREDICTED_CONFLICT'
    assert assess([],P,.21,0.).state=='STALE'
    tr=Tracker()
    tr.update(decode(Scan([2.,inf],0.,.01,0.),O,O,acquisition_s=0.))
    q=Pose(.2,0.,0.)
    t=tr.update(decode(Scan([1.8,inf],0.,.01,.1),q,q,acquisition_s=0.))[0]
    assert abs(t.velocity[0])<1e-8
    print('C1 raycast and timed path scenarios passed')
if __name__=='__main__':run()
