"""C1 v1: timestamped scans -> odom-frame tracks -> timed path hazard reports.

SI units, rear axle pose x-forward/y-left, yaw CCW. Odom must be estimated
from real sensors, never simulator truth. No actuation, no lane-change permit.
"""
from dataclasses import dataclass
from math import sin, cos, atan2, hypot, pi, isfinite, ceil, sqrt
from typing import Sequence
from c1_core import Scan, MIN_RANGE, MAX_RANGE, FRONT_EXTENT, REAR_EXTENT, CAR_WIDTH

Point = tuple[float,float]
MAX_SCAN_AGE=.20
MAX_TRACK_AGE=.35
MAX_PREDICTION=2.0
SENSOR_X=.225

@dataclass(frozen=True)
class Pose:
    x:float
    y:float
    yaw:float

@dataclass(frozen=True)
class Knot:
    t:float  # seconds after evaluation time
    pose:Pose  # rear axle, in same odom frame as tracks

@dataclass(frozen=True)
class Cluster:
    points:tuple[Point,...]
    @property
    def center(self):
        return (sum(p[0] for p in self.points)/len(self.points),
                sum(p[1] for p in self.points)/len(self.points))

@dataclass(frozen=True)
class Track:
    id:int
    points:tuple[Point,...]
    center:Point
    stamp:float
    velocity:Point|None
    hits:int

@dataclass(frozen=True)
class ScanFrame:
    stamp:float  # end of acquisition
    clusters:tuple[Cluster,...]
    valid_fraction:float
    masked_fraction:float

@dataclass(frozen=True)
class Hazard:
    state:str  # OBSERVED_CONFLICT / PREDICTED_CONFLICT / UNKNOWN / STALE
    ttc_s:float|None
    track_id:int|None
    clearance_m:float|None  # stationary/unknown-motion surface distance along path
    speed_cap_mps:float|None  # advisory from static braking envelope only
    visibility_verified:bool=False
    lane_change_allowed:bool=False

def angle_wrap(a):
    return atan2(sin(a),cos(a))

def interp(a:Pose,b:Pose,f:float)->Pose:
    return Pose(a.x+(b.x-a.x)*f,a.y+(b.y-a.y)*f,
                a.yaw+angle_wrap(b.yaw-a.yaw)*f)

def xy(p:Pose,x:float,y:float)->Point:
    c,s=cos(p.yaw),sin(p.yaw)
    return p.x+c*x-s*y,p.y+s*x+c*y

def finite_pose(p):
    return all(map(isfinite,(p.x,p.y,p.yaw)))

def blocked(angle, sectors):
    # Intervals in radians, positive CCW; may cross +/-pi.
    a=angle%(2*pi)
    return any((a-lo)%(2*pi)<=(hi-lo)%(2*pi) for lo,hi in sectors)

# Conservative PROVISIONAL rear mask from mounting study, not calibration.
DEFAULT_MASK=((150*pi/180,250*pi/180),)

def decode(scan:Scan, start_pose:Pose, end_pose:Pose, *,
           acquisition_s:float, sensor_x=SENSOR_X, sensor_y=0.,
           sensor_yaw=0., mask=DEFAULT_MASK)->ScanFrame:
    """Scan.stamp MUST be acquisition END. Rays ordered chronologically.
    Supply interpolated odom poses at acquisition start/end. For a Gazebo
    instantaneous scan use acquisition_s=0 and identical poses. Hardware
    adapters must verify ordering, timestamp and direction; not implemented.
    Missing / masked / NaN rays are unknown. No self-return assumption outside mask.
    """
    n=len(scan.ranges)
    if (n<2 or not finite_pose(start_pose) or not finite_pose(end_pose)
        or not all(map(isfinite,(scan.stamp,scan.angle_min,scan.angle_increment,
                                 acquisition_s,sensor_x,sensor_y,sensor_yaw)))
        or scan.angle_increment==0 or not 0<=acquisition_s<=.2
        or (acquisition_s==0 and start_pose!=end_pose)):
        raise ValueError('invalid scan/pose/timing')
    groups=[]; cur=[]; good=masked=0
    first=last=False
    for i,r in enumerate(scan.ranges):
        a=scan.angle_min+i*scan.angle_increment+sensor_yaw
        m=blocked(a,mask)
        masked+=int(m)
        valid=not m and isfinite(r) and MIN_RANGE<=r<=MAX_RANGE
        if i==0: first=valid
        if i==n-1: last=valid
        if not valid:
            if cur: groups.append(cur);cur=[]
            continue
        good+=1
        p=interp(start_pose,end_pose,i/(n-1))
        wx,wy=xy(p,sensor_x+r*cos(a),sensor_y+r*sin(a))
        if cur:
            q=cur[-1]
            threshold=max(.035,2.5*min(r,q[2])*abs(scan.angle_increment))
            if hypot(wx-q[0],wy-q[1])>threshold:
                groups.append(cur);cur=[]
        cur.append((wx,wy,r))
    if cur: groups.append(cur)
    # Only join true full-circle seam if acquisition motion permits.
    if first and last and len(groups)>1 and abs(n*abs(scan.angle_increment)-2*pi)<2*abs(scan.angle_increment):
        a,b=groups[0][0],groups[-1][-1]
        if hypot(a[0]-b[0],a[1]-b[1])<=max(.035,2.5*min(a[2],b[2])*abs(scan.angle_increment)):
            groups[0]=groups.pop()+groups[0]
    return ScanFrame(scan.stamp,tuple(Cluster(tuple((x,y) for x,y,_ in g))
                                     for g in groups),good/n,masked/n)

class Tracker:
    """Mutually unique association; ambiguous matches start new tracks.
    Velocity from odom-frame observed surface centroid, not vehicle center.
    Tentative/missed tracks remain hazards, never positive clearance evidence.
    """
    def __init__(self, max_speed=5.0, retention=MAX_TRACK_AGE):
        if not isfinite(max_speed) or not 0<max_speed<=12 or not isfinite(retention) or not .1<=retention<=.6:
            raise ValueError('invalid tracker limits')
        self.max_speed=max_speed;self.retention=retention
        self.tracks=[];self.last_stamp=None;self.next_id=1

    def update(self,frame:ScanFrame)->tuple[Track,...]:
        if not isfinite(frame.stamp) or (self.last_stamp is not None and frame.stamp<=self.last_stamp):
            raise ValueError('non-monotonic scan')
        self.last_stamp=frame.stamp
        old=[t for t in self.tracks if frame.stamp-t.stamp<=self.retention]
        cs=frame.clusters
        centers=[c.center for c in cs]
        by_old=[[] for _ in old]
        by_new=[[] for _ in cs]
        for i,t in enumerate(old):
            dt=frame.stamp-t.stamp
            vx,vy=t.velocity or (0.,0.)
            px,py=t.center[0]+vx*dt,t.center[1]+vy*dt
            gate=min(1.25,.08+min(self.max_speed,8.)*dt) if t.velocity is None else min(.55,.10+2.*dt)
            for j,(cx,cy) in enumerate(centers):
                d=hypot(cx-px,cy-py)
                if d<=gate:
                    by_old[i].append((d,j));by_new[j].append((d,i))
        def unique(items):
            items=sorted(items)
            return items[0][1] if items and (len(items)==1 or items[1][0]-items[0][0]>.045) else None
        forward={i:unique(items) for i,items in enumerate(by_old)}
        reverse={j:unique(items) for j,items in enumerate(by_new)}
        pairs={j:i for i,j in forward.items() if j is not None and reverse[j]==i}
        new=[]
        for j,c in enumerate(cs):
            if j not in pairs:
                new.append(Track(self.next_id,c.points,c.center,frame.stamp,None,1))
                self.next_id+=1;continue
            t=old[pairs[j]];dt=frame.stamp-t.stamp
            v=((c.center[0]-t.center[0])/dt,(c.center[1]-t.center[1])/dt)
            # Reject implausible centroid jumps; retain track as unknown velocity.
            if hypot(*v)>self.max_speed: v=None
            elif t.velocity is not None:
                v=tuple(.65*a+.35*b for a,b in zip(v,t.velocity))
            new.append(Track(t.id,c.points,c.center,frame.stamp,v,t.hits+1))
        new.extend(t for i,t in enumerate(old) if i not in pairs.values())
        self.tracks=new
        return tuple(new)

def dense_path(knots:Sequence[Knot])->list[tuple[float,Pose,float]]:
    if (len(knots)<2 or knots[0].t!=0 or knots[-1].t>MAX_PREDICTION
        or any(not isfinite(k.t) or not finite_pose(k.pose) for k in knots)):
        raise ValueError('invalid timed path')
    result=[(0.,knots[0].pose,0.)];dist=0.
    for a,b in zip(knots,knots[1:]):
        dt=b.t-a.t
        if dt<=0: raise ValueError('non-monotonic path time')
        ds=hypot(b.pose.x-a.pose.x,b.pose.y-a.pose.y)
        dyaw=abs(angle_wrap(b.pose.yaw-a.pose.yaw))
        steps=max(1,ceil(dt/.025),ceil(ds/.025),ceil(dyaw/.04))
        for k in range(1,steps+1):
            f=k/steps
            result.append((a.t+dt*f,interp(a.pose,b.pose,f),dist+ds*f))
        dist+=ds
    return result

def inside(p:Point,ego:Pose,pad:float)->bool:
    dx,dy=p[0]-ego.x,p[1]-ego.y
    c,s=cos(ego.yaw),sin(ego.yaw)
    x,y=c*dx+s*dy,-s*dx+c*dy
    return -REAR_EXTENT-pad<=x<=FRONT_EXTENT+pad and abs(y)<=CAR_WIDTH/2+pad

def assess(tracks:Sequence[Track],knots:Sequence[Knot],now:float,
           scan_stamp:float, *,reaction_s=.20,decel_mps2=2.0)->Hazard:
    """Evaluate surface intersections against oriented vehicle footprint.
    Motion prediction uses constant velocity; unknown velocities treated as
    static hypotheses, not a certified forecast. Missing surface/visibility
    and accelerating objects are NOT guaranteed safe. No motor control.
    """
    if not all(map(isfinite,(now,scan_stamp,reaction_s,decel_mps2))) or reaction_s<0 or decel_mps2<=0:
        raise ValueError('invalid assessment arguments')
    if not 0<=now-scan_stamp<=MAX_SCAN_AGE:
        return Hazard('STALE',None,None,None,0.)
    samples=dense_path(knots)
    first=None;static_gap=None
    for t in tracks:
        age=now-t.stamp
        if not 0<=age<=MAX_TRACK_AGE: continue
        vx,vy=t.velocity or (0.,0.)
        # Extrapolate from measurement to evaluation time. Surface geometry,
        # velocity and path sampling allowance are provisional.
        pts=[(x+vx*age,y+vy*age) for x,y in t.points]
        for future,pose,dist in samples:
            if (t.velocity is None or hypot(vx,vy)<.15) and any(inside(p,pose,.045) for p in pts):
                static_gap=dist if static_gap is None else min(static_gap,dist)
            pad=.045+min(.08,.04*(age+future))
            if any(inside((x+vx*future,y+vy*future),pose,pad) for x,y in pts):
                kind='OBSERVED_CONFLICT' if future==0 and age<.13 else 'PREDICTED_CONFLICT'
                candidate=(future,t.id,kind)
                if first is None or candidate<first: first=candidate
                # Continue to determine static envelope for advisory cap.
    cap=None
    if static_gap is not None:
        # v*t_react + v^2/(2a) <= gap. Real braking requires measurement.
        cap=max(0.,sqrt((decel_mps2*reaction_s)**2+2*decel_mps2*static_gap)-decel_mps2*reaction_s)
    if first is not None:
        return Hazard(first[2],first[0],first[1],static_gap,cap)
    return Hazard('UNKNOWN',None,None,static_gap,cap)

def relative_velocity(track:Track,ego:Pose,ego_world_velocity:Point)->Point|None:
    """Return relative translational velocity in ego axes; not rotating-frame derivative."""
    if track.velocity is None:return None
    dx=track.velocity[0]-ego_world_velocity[0]
    dy=track.velocity[1]-ego_world_velocity[1]
    c,s=cos(ego.yaw),sin(ego.yaw)
    return c*dx+s*dy,-s*dx+c*dy
