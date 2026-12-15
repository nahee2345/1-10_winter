"""Independent C1 perception; no camera, ROS, map, pose truth or motor output.

Axes: rear axle x forward, y left. Scan-only tracks are in moving ego axes:
their apparent velocity includes ego translation AND rotation. They are not
world target velocity. Constant-relative-motion TTC is diagnostic, not a
trajectory certificate. All missing/masked returns remain unknown.
"""
from dataclasses import dataclass, asdict
from math import atan2, cos, sin, pi, hypot, isfinite, isnan, inf, sqrt
from c1_core import Scan, MIN_RANGE, MAX_RANGE, CAR_WIDTH, FRONT_EXTENT, REAR_EXTENT
from c1_tracking import Pose, Tracker, ScanFrame, Cluster, decode, blocked, DEFAULT_MASK, SENSOR_X, MAX_SCAN_AGE

O=Pose(0.,0.,0.)
SECTOR_COUNT=360
SECTOR_WIDTH_DEG=360./SECTOR_COUNT
HORIZON=2.
PAD=.045
MAX_RAYS=2048

@dataclass(frozen=True)
class Sector:
    start_deg:float
    end_deg:float
    hits:int
    no_return:int
    invalid:int
    masked:int
    nearest_m:float|None
    state:str

def valid_geometry(scan):
    n=len(scan.ranges)
    return (2<=n<=MAX_RAYS and all(map(isfinite,(scan.stamp,scan.angle_min,scan.angle_increment)))
            and scan.angle_increment!=0 and (n-1)*abs(scan.angle_increment)<=2*pi+.03)

def sectors(scan,mask=DEFAULT_MASK,sensor_yaw=0.):
    bins=[[0,0,0,0,None] for _ in range(SECTOR_COUNT)]
    for i,r in enumerate(scan.ranges):
        a=scan.angle_min+i*scan.angle_increment+sensor_yaw
        k=min(SECTOR_COUNT-1,int((a%(2*pi))*SECTOR_COUNT/(2*pi)))
        b=bins[k]
        if blocked(a,mask): b[3]+=1
        elif isfinite(r) and MIN_RANGE<=r<=MAX_RANGE:
            b[0]+=1;b[4]=r if b[4] is None else min(b[4],r)
        elif r==inf: b[1]+=1
        else: b[2]+=1
    out=[]
    for i,(hits,missing,bad,masked,near) in enumerate(bins):
        state=('RETURN' if hits else 'MASKED' if masked and not missing and not bad
               else 'UNKNOWN')
        out.append(Sector(i*SECTOR_WIDTH_DEG,(i+1)*SECTOR_WIDTH_DEG,hits,missing,bad,masked,near,state))
    return tuple(out)

def swept_point_ttc(x,y,vx,vy,pad=PAD):
    """Exact point vs stationary padded ego box under constant relative velocity.
    Slab intersection; no extrapolation beyond HORIZON. Ego yaw changes,
    hidden object extent and acceleration are not modeled here.
    """
    entry,exit=0.,HORIZON
    for p,v,lo,hi in ((x,vx,-REAR_EXTENT-pad,FRONT_EXTENT+pad),
                     (y,vy,-CAR_WIDTH/2-pad,CAR_WIDTH/2+pad)):
        if abs(v)<1e-9:
            if not lo<=p<=hi:return None
            continue
        a,b=(lo-p)/v,(hi-p)/v
        entry=max(entry,min(a,b));exit=min(exit,max(a,b))
        if entry>exit:return None
    return entry

def box_gap(x,y):
    return hypot(max(-REAR_EXTENT-x,0.,x-FRONT_EXTENT),max(abs(y)-CAR_WIDTH/2,0.))

def describe(t,now):
    age=now-t.stamp
    vx,vy=t.velocity or (0.,0.)
    pts=[(x+vx*age,y+vy*age) for x,y in t.points]
    cx,cy=t.center[0]+vx*age,t.center[1]+vy*age
    dx=max(x for x,y in pts)-min(x for x,y in pts)
    dy=max(y for x,y in pts)-min(y for x,y in pts)
    # Shape heuristic only; never filters obstacles or establishes vehicle pose.
    span=hypot(dx,dy)
    typ='VEHICLE_CANDIDATE' if len(pts)>=2 and .04<=span<=.60 else 'UNCLASSIFIED'
    times=[v for x,y in pts if (v:=swept_point_ttc(x,y,vx,vy,PAD+min(.05,age*.15))) is not None]
    ttc=min(times) if times else None
    near=min(box_gap(x,y) for x,y in pts)
    sensor_range=hypot(cx-SENSOR_X,cy)
    radial=None if t.velocity is None or sensor_range<1e-6 else -((cx-SENSOR_X)*vx+cy*vy)/sensor_range
    return dict(id=t.id,classification=typ,point_count=len(pts),center_m=[cx,cy],
                observed_span_m=span,nearest_body_gap_m=near,
                apparent_velocity_mps=None if t.velocity is None else [vx,vy],
                radial_closing_mps=radial,ttc_s=ttc,age_s=age,hits=t.hits,
                fresh=t.stamp==now,points_m=pts)

class Perception:
    def __init__(self,mask=DEFAULT_MASK,sensor_yaw=0.):
        self.mask=tuple(mask);self.sensor_yaw=sensor_yaw;self.tracker=Tracker()
        if (not isfinite(sensor_yaw) or any(not all(map(isfinite,p)) for p in self.mask)):
            raise ValueError('invalid mount calibration')
        self.last=None;self.report=None

    def ingest(self,scan):
        if not valid_geometry(scan):raise ValueError('invalid scan geometry')
        if self.last is not None and scan.stamp<=self.last:
            raise ValueError('non-monotonic scan')
        period=None if self.last is None else scan.stamp-self.last
        if period is not None and period>.35:self.tracker=Tracker()
        # Scan-only: do NOT claim motion deskew without external odometry.
        f=decode(scan,O,O,acquisition_s=0.,sensor_yaw=self.sensor_yaw,mask=self.mask)
        ss=sectors(scan,self.mask,self.sensor_yaw)
        tracks=self.tracker.update(f)
        objects=[describe(t,scan.stamp) for t in tracks]
        conflicts=[o for o in objects if o['ttc_s'] is not None]
        first=min(conflicts,key=lambda o:o['ttc_s']) if conflicts else None
        coverage=(len(scan.ranges)-1)*abs(scan.angle_increment)
        bad=sum(s.invalid for s in ss); missing=sum(s.no_return for s in ss)
        n=len(scan.ranges)
        health=('DEGRADED' if coverage<2*pi-.10 or bad/n>.10
                or (period is not None and period>.15) or not f.clusters
                else 'RECEIVING')
        if first and first['ttc_s']==0:
            risk='IMMEDIATE_PROXIMITY'
        elif first:
            risk='APPARENT_CONFLICT'
        else:
            risk='UNKNOWN'
        self.last=scan.stamp
        self.report=dict(stamp=scan.stamp,period_s=period,health=health,risk=risk,
                         nearest_ttc_s=None if first is None else first['ttc_s'],
                         nearest_track_id=None if first is None else first['id'],
                         valid_fraction=f.valid_fraction,masked_fraction=f.masked_fraction,
                         invalid_fraction=bad/n,no_return_fraction=missing/n,
                         objects=objects,sectors=[asdict(s) for s in ss],
                         velocity_frame='apparent_moving_ego',deskew_applied=False,
                         visibility_verified=False,lane_change_allowed=False)
        return self.report

    def status(self,now):
        if not isfinite(now):raise ValueError('invalid clock')
        if self.last is None or not 0<=now-self.last<=MAX_SCAN_AGE:
            return dict(health='STALE',risk='UNKNOWN',stamp=self.last,
                        visibility_verified=False,lane_change_allowed=False,
                        objects=[],sectors=[])
        return self.report

def self_test():
    from math import isclose
    p=Perception(mask=())
    # Single beam at front, repeated with closing displacement.
    def scan(t,r):
        rays=[inf]*500;rays[250]=r
        return Scan(rays,-pi,2*pi/500,t)
    a=p.ingest(scan(0.,1.))
    assert len(a['objects'])==1 and a['objects'][0]['apparent_velocity_mps'] is None
    b=p.ingest(scan(.1,.8))
    assert b['objects'][0]['id']==a['objects'][0]['id']
    assert isclose(b['objects'][0]['apparent_velocity_mps'][0],-2.)
    assert b['risk']=='APPARENT_CONFLICT' and .25<b['nearest_ttc_s']<.40
    assert not b['lane_change_allowed'] and not b['deskew_applied']
    assert p.status(.31)['health']=='STALE'
    assert swept_point_ttc(1.,.45,-2.,0.) is None
    assert swept_point_ttc(1.,0.,-2.,0.) is not None
    assert swept_point_ttc(.1,0.,0.,0.)==0
    assert swept_point_ttc(1.,0.,2.,0.) is None
    q=Perception()
    r=q.ingest(Scan([inf]*500,-pi,2*pi/500,0.))
    assert r['health']=='DEGRADED' and r['risk']=='UNKNOWN'
    assert r['masked_fraction']>.25
    assert len(r['sectors'])==360
    assert r['sectors'][0]['start_deg']==0. and r['sectors'][0]['end_deg']==1.
    assert r['sectors'][-1]['end_deg']==360.
    assert any(s['state']=='MASKED' for s in r['sectors'])
    assert all(s['state']!='FREE' for s in r['sectors'])
    try:q.ingest(Scan([inf]*500,-pi,2*pi/500,0.))
    except ValueError:pass
    else:raise AssertionError('duplicate timestamp accepted')
    print('C1 independent perception synthetic tests passed')

if __name__=='__main__':
    self_test()
