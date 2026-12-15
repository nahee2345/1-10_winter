"""C1 scan processing prototype; SI units, x forward, y left, rear-axle origin.

No ground truth, map, or simulator pose is used. Paths must come from perception.
No motor commands: an empty detection is not permission to accelerate.
"""
from dataclasses import dataclass
from math import cos, sin, hypot, isfinite, pi
from typing import Sequence

SCAN_HZ = 10.0
SCAN_POINTS = 500
MIN_RANGE = 0.05
MAX_RANGE = 12.0
CAR_WIDTH = 0.189
CAR_LENGTH = 0.497
FRONT_EXTENT = 0.377  # provisional; verify after bumper removal
REAR_EXTENT = CAR_LENGTH - FRONT_EXTENT
MARGIN = 0.04
Point = tuple[float, float]

@dataclass(frozen=True)
class Scan:
    ranges: Sequence[float]
    angle_min: float
    angle_increment: float
    stamp: float

@dataclass(frozen=True)
class Detection:
    points: tuple[Point, ...]
    nearest_range: float
    vehicle_like: bool

def detect(scan: Scan, sensor_x: float, sensor_y: float,
           sensor_yaw: float = 0.0) -> list[Detection]:
    """Cluster adjacent scan returns; retain even singletons as hazards.
    Infinity means no return, not necessarily free space. Mount offsets must
    be measured. No size-based exclusion or self-filter is applied here.
    """
    if (not scan.ranges or not isfinite(scan.stamp)
        or not all(map(isfinite, (scan.angle_min, scan.angle_increment,
                                   sensor_x, sensor_y, sensor_yaw)))
        or scan.angle_increment == 0):
        raise ValueError("invalid scan geometry")
    groups = []
    current = []
    for i, r in enumerate(scan.ranges):
        if not isfinite(r) or not MIN_RANGE <= r <= MAX_RANGE:
            if current:
                groups.append(current)
                current = []
            continue
        angle = scan.angle_min + i * scan.angle_increment + sensor_yaw
        p = (sensor_x + r*cos(angle), sensor_y + r*sin(angle), r)
        if current:
            q = current[-1]
            # Range-adaptive threshold; tune using physical C1 recordings.
            limit = max(0.035, 2.5*min(r,q[2])*abs(scan.angle_increment))
            if hypot(p[0]-q[0], p[1]-q[1]) > limit:
                groups.append(current)
                current = []
        current.append(p)
    if current:
        groups.append(current)
    # Join across the angular seam only if both endpoint returns are valid.
    if len(groups) > 1 and abs(len(scan.ranges)*abs(scan.angle_increment)-2*pi) < 2*abs(scan.angle_increment):
        a,b = groups[0][0],groups[-1][-1]
        if (isfinite(scan.ranges[0]) and MIN_RANGE <= scan.ranges[0] <= MAX_RANGE
            and isfinite(scan.ranges[-1]) and MIN_RANGE <= scan.ranges[-1] <= MAX_RANGE
            and hypot(a[0]-b[0],a[1]-b[1]) <= max(0.035,2.5*min(a[2],b[2])*abs(scan.angle_increment))):
            groups[0] = groups.pop() + groups[0]
    out = []
    for g in groups:
        pts = tuple((x,y) for x,y,_ in g)
        span = hypot(max(x for x,y in pts)-min(x for x,y in pts),
                     max(y for x,y in pts)-min(y for x,y in pts))
        # Partial views are expected; this flag is only a heuristic.
        out.append(Detection(pts,min(r for x,y,r in g),len(g)>=2 and 0.04<=span<=0.60))
    return out

def path_clearance(detections: Sequence[Detection], path: Sequence[Point]) -> float | None:
    """Approximate rear-axle path corridor, not an exact swept polygon.
    Return earliest along-path distance minus provisional front extent,
    or None for no observed intersection. Paths must start at ego origin
    for a forward maneuver; do not infer safety from None.
    """
    if len(path)<2 or any(not all(map(isfinite,p)) for p in path):
        raise ValueError("invalid path")
    if hypot(*path[0]) > 0.001:
        raise ValueError("path must start at rear axle")
    radius = CAR_WIDTH/2 + MARGIN
    best = None
    travelled = 0.0
    for a,b in zip(path,path[1:]):
        dx,dy=b[0]-a[0],b[1]-a[1]
        length=hypot(dx,dy)
        if length<1e-9:
            continue
        for d in detections:
            for x,y in d.points:
                t=((x-a[0])*dx+(y-a[1])*dy)/(length*length)
                if t<0 or t>1:
                    continue
                if hypot(x-a[0]-t*dx,y-a[1]-t*dy)<=radius:
                    gap=max(0.0,travelled+t*length-FRONT_EXTENT)
                    best=gap if best is None else min(best,gap)
        travelled+=length
    if travelled<1e-9:
        raise ValueError("zero-length path")
    return best

def ttc(clearance: float | None, closing_speed: float | None) -> float | None:
    """Closing speed is positive toward ego; must be estimated with ego-motion
    compensation and tracked target data. Unknown is not infinity."""
    if clearance is None or closing_speed is None:
        return None
    if not isfinite(clearance) or not isfinite(closing_speed) or clearance<0:
        raise ValueError("invalid TTC input")
    if clearance==0:
        return 0.0
    return clearance/closing_speed if closing_speed>0 else float("inf")

def self_test():
    from math import isclose
    straight=[(0.,0.),(4.,0.)]
    curved=[(0.,0.),(0.5,0.),(1.,0.5),(1.,1.5)]
    def obj(x,y): return Detection(((x,y),),hypot(x,y),False)
    assert isclose(path_clearance([obj(1,0)],straight),1-FRONT_EXTENT)
    assert path_clearance([obj(1,0.5)],straight) is None
    assert path_clearance([obj(1,1)],curved) is not None
    assert path_clearance([obj(1.5,1)],curved) is None
    assert path_clearance([obj(.2,0)],straight)==0
    assert ttc(1.,2.)==.5 and ttc(1.,None) is None
    assert ttc(1.,-1.)==float("inf") and ttc(0.,0.)==0
    s=Scan([float("inf"),1.,1.,float("nan"),2.],-.02,.01,0.)
    ds=detect(s,0.,0.)
    assert len(ds)==2 and len(ds[0].points)==2 and len(ds[1].points)==1
    r=[float("inf")]*500
    r[0]=r[-1]=1.
    assert len(detect(Scan(r,-pi,2*pi/500,0.),0.,0.))==1
    print("C1 prototype: 9 synthetic checks passed")

if __name__ == "__main__":
    self_test()
