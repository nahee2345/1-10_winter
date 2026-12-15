"""Deterministic synthetic regression and CI timing. Not real C1 calibration.
Run in GitHub Actions; benchmark is a hosted CPU observation, not Jetson timing.
"""
from math import pi,inf,hypot
from random import Random
from time import perf_counter
from statistics import median
import json
from pathlib import Path
from c1_core import Scan
from c1_tracking import Pose,Knot,Track
from c1_scenarios import raycast
from c1_pipeline_v3 import FrontC1V3
from c1_track_zone import Zone
from c1_prediction_v2 import predict
from c1_curve_risk import curve_conflict,ray_evidence
from c1_maneuver import ManeuverAdvisor

O=Pose(0.,0.,0.)
P=[Knot(0.,O),Knot(2.,Pose(4.,0.,0.))]
def z(t):return Zone(t,((-1.,.85),(6.,.85)),((-1.,-.85),(6.,-.85)),'odom')
def t(i,x,y,v):
    return Track(i,((x,y-.06),(x,y+.06)),(x,y),0.,v,3)

def noisy(scan,seed,drop=.15,sigma=.015):
    rng=Random(seed);out=[]
    for r in scan.ranges:
        if r==inf:out.append(r)
        elif rng.random()<drop:out.append(inf)
        else:out.append(max(.05,r+rng.gauss(0,sigma)))
    return Scan(out,scan.angle_min,scan.angle_increment,scan.stamp)

def run():
    # Stationary vehicle with noise and lost returns; raw singleton retained.
    f=FrontC1V3(mask=())
    for i in range(5):
        scan=noisy(raycast(i*.1,[(1.8,0.,0.)]),i)
        f.ingest(scan,O,O,0.)
    r=f.report(.4,O,(2.,0.),zone=z(.4),paths={'follow':P})
    assert r['objects'] and r['possible_hazard'] and not r['overtake_allowed']
    # Invalid values across majority of scan should not be healthy.
    rays=[float('nan')]*500;rays[250]=1.
    f.ingest(Scan(rays,-pi,2*pi/500,.5),O,O,0.)
    r=f.report(.5,O,(2.,0.),zone=z(.5),paths={'follow':P})
    assert r['health']=='DEGRADED' and r['maneuver']['stop_requested']
    # Delayed or lost scans, even if the last return is present.
    f.ingest(raycast(.7,[(1.8,0.,0.)]),O,O,0.)
    assert f.report(.7,O,(2.,0.),zone=z(.7),paths={'follow':P})['health']=='DEGRADED'
    assert f.report(.91,O,(2.,0.))['health']=='STALE'
    # Sudden target disappearance: retain hazard track, no clearance.
    g=FrontC1V3(mask=())
    g.ingest(raycast(0.,[(1.8,0.,0.)]),O,O,0.)
    g.ingest(raycast(.1,[]),O,O,0.)
    r=g.report(.1,O,(2.,0.),zone=z(.1),paths={'follow':P})
    assert r['objects'] and r['health']=='DEGRADED'
    # Opposing traffic, crossing, and stationary target.
    for tr in (t(1,2.,0.,(-2.,0.)),t(2,1.3,.8,(0.,-2.)),t(3,1.8,0.,(0.,0.))):
        r=predict([tr],P,0.,0.,ego_speed=2.)
        assert r['nominal_ttc_s'] is not None
    # Simultaneous convergence: assess two targets on opposite sides.
    r=predict([t(4,1.8,.45,(0.,-.7)),t(5,1.8,-.45,(0.,.7))],P,0.,0.)
    assert sum(o['nominal_ttc_s'] is not None for o in r['objects'])==2
    # Same-speed leader: speculative braking remains possible, not nominal.
    r=predict([t(6,1.8,0.,(2.,0.))],P,0.,0.,ego_speed=2.)
    assert r['nominal_ttc_s'] is None and r['possible_ttc_s'] is not None
    a=ManeuverAdvisor()
    r['within_observed_boundary']=True
    q=a.update(0.,dict(health='RECEIVING',boundary_valid=True,path_risks={'follow':r}),speed=2.)
    assert q['state']=='POSSIBLE_HAZARD_REVIEW' and not q['stop_requested']
    # A 90-degree ego curve and a moving target: preserve possible/curve risk.
    from math import sin,cos
    k=[Knot(i/10,Pose(.5*sin(i*pi/20),.5*(1-cos(i*pi/20)),i*pi/20)) for i in range(11)]
    r=curve_conflict([t(7,.5,.7,(0.,.5))],k,0.)
    assert r['curve_ttc_s'] is not None
    # Repeated stale observation cannot become a restart permission.
    a=ManeuverAdvisor()
    good=dict(state='UNKNOWN',within_observed_boundary=True)
    for i in range(8):
        q=a.update(i*.1,dict(health='RECEIVING',boundary_valid=True,scan_stamp=0.,path_risks={'follow':good}),speed=0.,phase='STOPPED')
    assert q['state']!='RESTART_REVIEW' and not q['restart_allowed']
    # Broad-phase must never reject any actual OBB intersection.
    from c1_prediction_v2 import Box,overlap,moved,shape_radius,broad_possible,envelope_candidates
    from c1_curve_risk import curve_boxes
    rng=Random(1234)
    tr=t(8,1.8,0.,(1.5,.3))
    observed,boxes=envelope_candidates(tr);boxes=(observed,)+boxes
    radius=shape_radius(tr.center,boxes)
    for i in range(200):
        e=Box(rng.uniform(-2.,5.),rng.uniform(-2.,2.),rng.uniform(-pi,pi),.3,.15)
        dx,dy,pad=rng.uniform(-2.,2.),rng.uniform(-2.,2.),rng.uniform(0.,.5)
        direct=any(overlap(e,moved(b,dx,dy,pad)) for b in boxes)
        broad=broad_possible(e,tr.center[0]+dx,tr.center[1]+dy,radius,pad)
        assert not direct or broad
        dt=rng.uniform(0.,2.)
        brute=any(overlap(e,b) for b in curve_boxes(tr,boxes,dt))
        fast=any(overlap(e,b) for b in curve_boxes(tr,boxes,dt,query=e,radius=radius))
        assert brute==fast
    print('C1 robustness scenarios passed')

def benchmark():
    # 14 moving targets, three timed candidate paths, no pre-warmed new-track geometry.
    cars=[(1.+i//3*.7,(i%3-1)*.45,0.) for i in range(14)]
    def paths():
        return {'follow':P,'left':[Knot(0.,O),Knot(1.,Pose(2.,.45,0.)),Knot(2.,Pose(4.,.45,0.))],
                'right':[Knot(0.,O),Knot(1.,Pose(2.,-.45,0.)),Knot(2.,Pose(4.,-.45,0.))]}
    # Force 14 tracks even if synthetic raycast occludes some; measure full
    # prediction workload separately from scan ingestion.
    f=FrontC1V3(mask=())
    scan=raycast(0.,cars);f.ingest(scan,O,O,0.)
    elapsed=[]
    for i in range(7):
        f.tracks=tuple(Track(j+1,((x+i*.001,y-.06),(x+i*.001,y+.06)),(x+i*.001,y),0.,(1.,0.),3)
                       for j,(x,y,_) in enumerate(cars))
        start=perf_counter()
        f.report(0.,O,(2.,0.),zone=z(0.),paths=paths(),advise=False)
        elapsed.append((perf_counter()-start)*1000)
    result=dict(targets=14,paths=3,iterations=len(elapsed),median_ms=round(median(elapsed),3),
                max_ms=round(max(elapsed),3),budget_ms=100,
                budget_met=max(elapsed)<=100,platform='GitHub hosted CPU; report-only, synthetic tracks')
    Path('results').mkdir(exist_ok=True)
    Path('results/c1_v3_benchmark.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result))
if __name__=='__main__':
    run()
    benchmark()
