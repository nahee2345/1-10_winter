"""Experimental camera-only pure pursuit; no track or pose input."""
import math
import numpy as np
L=.257
CAMERA_X=.1285
MAX_K=math.tan(math.radians(28))/L
MAX_SPEED=10./3.6
CORNER_SPEED=6./3.6
BRAKE=1.5  # provisional available deceleration, m/s^2
BUFFER=.25  # latency and curvature-estimation margin, m

def candidates(paths):
    out=[]
    for p in paths:
        a=np.asarray(p['points_xy_m'],float)
        if a.ndim!=2 or a.shape[1]!=2 or len(a)<4 or not np.isfinite(a).all():continue
        if p['length_m']<.25:continue
        out.append(a)
    return out

def resample(a):
    s=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(a,axis=0),axis=1))]
    keep=np.r_[True,np.diff(s)>1e-6];s=s[keep];a=a[keep]
    if s[-1]<.30:return None
    t=np.arange(0.,s[-1]+1e-9,.10)
    return t,np.column_stack([np.interp(t,s,a[:,j]) for j in (0,1)])

def curve_limits(a):
    """Three-point curvature over 0.4 m, distance from the rear axle."""
    sampled=resample(a)
    if sampled is None:return []
    s,p=sampled;out=[]
    for i in range(2,len(p)-2):
        u=p[i]-p[i-2];v=p[i+2]-p[i];c=u+v
        den=np.linalg.norm(u)*np.linalg.norm(v)*np.linalg.norm(c)
        if den<1e-8:continue
        k=abs(2*(u[0]*v[1]-u[1]*v[0])/den)
        d=max(0.,float(np.linalg.norm(p[0]+[CAMERA_X,0.])+s[i-2]-BUFFER))
        if k>=.30:out.append((d,k))
    return out

def matched_wide(a,paths):
    """Only extend the selected near stripe using overlapping observations."""
    sample=resample(a)
    if sample is None:return None
    _,p=sample;probe=p[:min(4,len(p))];matches=[]
    for b in candidates(paths):
        d=np.linalg.norm(probe[:,None,:]-b[None,:,:],axis=2)
        if np.max(np.min(d,axis=1))<=.075:matches.append(b)
    return matches[0] if len(matches)==1 else None

def command(paths,speed=.30,wide_paths=None,previous_anchor=None):
    if not math.isfinite(speed) or not 0<speed<=MAX_SPEED:raise ValueError('test speed must be <=10km/h')
    adaptive=speed>8./3.6+1e-9
    central=[a for a in candidates(paths) if abs(a[0,1])<=.20]
    if len(central)!=1:return 0.,0.,'CENTRAL_PATH_UNCERTAIN'
    a=central[0]
    if adaptive and previous_anchor is not None and abs(a[0,1]-previous_anchor)>.14:
        return 0.,0.,'LANE_CONTINUITY_LOST'
    b=a.copy();b[:,0]+=CAMERA_X
    distances=np.linalg.norm(b,axis=1)
    ix=np.flatnonzero(distances>=.55)
    if not ix.size:return 0.,0.,'LOOKAHEAD_NOT_OBSERVED'
    i=int(ix[0]);p=b[i]
    if i>0 and distances[i]>distances[i-1]:
        p=b[i-1]+(b[i]-b[i-1])*(.55-distances[i-1])/(distances[i]-distances[i-1])
    if p[0]<=.20 or abs(p[1])>.35:return 0.,0.,'TARGET_UNSAFE'
    raw_k=float(2*p[1]/np.dot(p,p));k=float(np.clip(raw_k,-MAX_K,MAX_K))
    if adaptive:
        wide=matched_wide(a,wide_paths or [])
        # Never accelerate to 10 without enough uniquely matched visible road.
        support=0. if wide is None else float(np.linalg.norm(wide[0]+[CAMERA_X,0.])+np.linalg.norm(np.diff(wide,axis=0),axis=1).sum())
        speed=min(speed,math.sqrt(CORNER_SPEED**2+2*BRAKE*max(0.,support-BUFFER)))
        for path in (a,wide):
            if path is None:continue
            for distance,curvature in curve_limits(path):
                corner=min(CORNER_SPEED,math.sqrt(5./curvature))
                if path is a and distance<=.30:speed=min(speed,corner)
                speed=min(speed,math.sqrt(corner**2+2*BRAKE*distance))
        # Immediate correction dominates preview on an already tight turn.
        if abs(raw_k)>=.45:speed=min(speed,CORNER_SPEED)
        if abs(raw_k)>=.95*MAX_K or abs(a[0,1])>=.12:speed=min(speed,4./3.6)
    return speed,speed*k,'TRACKING'

class CameraController:
    def __init__(self):self.anchor=None;self.speed=0.;self.stamp=None
    def update(self,paths,speed,wide_paths,stamp_ns):
        v,w,state=command(paths,speed,wide_paths,self.anchor)
        if speed>8./3.6+1e-9 and state=='TRACKING':
            # Keep continuity across temporary missing frames, never switch to
            # an ambiguous neighboring stripe. Acceleration limited, braking immediate.
            self.anchor=next(a[0,1] for a in candidates(paths) if abs(a[0,1])<=.20)
            dt=0. if self.stamp is None else max(0.,min(.15,(stamp_ns-self.stamp)/1e9))
            limited=min(v,self.speed+2.*dt) if self.stamp is not None else min(v,.30)
            w=w*limited/v if v else 0.;v=limited
        self.speed=v;self.stamp=stamp_ns
        return v,w,state
