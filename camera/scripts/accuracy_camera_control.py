"""Accuracy-first camera-only controller; no pose or map feedback."""
import math
import numpy as np
from moving_camera_control import CAMERA_X,L,MAX_K,candidates,curve_limits,matched_wide
STRAIGHT_SPEED=6./3.6
CORNER_SPEED=3./3.6
RECOVERY_SPEED=2./3.6

def anchor(a):
    # Compare lateral location at a fixed camera-relative longitudinal station.
    for p,q in zip(a[:-1],a[1:]):
        if p[0]<=.35<=q[0] and q[0]-p[0]>1e-6:
            return float(p[1]+(.35-p[0])*(q[1]-p[1])/(q[0]-p[0]))
    return float(a[0,1]) if abs(a[0,0]-.35)<=.10 else None

def choose(paths,previous=None):
    pool=[]
    for a in candidates(paths):
        y=anchor(a)
        if y is not None and abs(y)<=.20:pool.append((a,y))
    if previous is not None:
        pool=[(a,y) for a,y in pool if abs(y-previous)<=.12]
    return pool[0] if len(pool)==1 else (None,None)

def line_fit(a):
    # Fit multiple observed points, not a single noisy pursuit point.
    b=a.copy();b[:,0]+=CAMERA_X
    b=b[b[:,0]<=b[0,0]+.65]
    if len(b)<5 or np.ptp(b[:,0])<.25:return None
    x,y=b.T
    A=np.column_stack((np.ones(len(x)),x))
    intercept,slope=np.linalg.lstsq(A,y,rcond=None)[0]
    residual=y-(intercept+slope*x)
    keep=np.abs(residual-np.median(residual))<=max(.008,3.*np.median(np.abs(residual-np.median(residual))))
    if keep.sum()>=5 and np.ptp(x[keep])>=.25:
        intercept,slope=np.linalg.lstsq(A[keep],y[keep],rcond=None)[0]
    residual=y-(intercept+slope*x)
    return float(intercept),float(math.atan(slope)),float(np.sqrt(np.mean(residual**2))),float(np.max(np.abs(residual)))

def pursuit(a,lookahead):
    b=a.copy();b[:,0]+=CAMERA_X
    d=np.linalg.norm(b,axis=1)
    if np.max(d)<.43:return None
    lookahead=min(lookahead,float(np.max(d)))
    i=int(np.flatnonzero(d>=lookahead)[0]);p=b[i]
    if i and d[i]>d[i-1]:p=b[i-1]+(b[i]-b[i-1])*(lookahead-d[i-1])/(d[i]-d[i-1])
    if p[0]<=.20 or abs(p[1])>.35:return None
    return float(np.clip(2*p[1]/np.dot(p,p),-MAX_K,MAX_K))

class AccuracyController:
    def __init__(self):
        self.anchor=None;self.speed=0.;self.stamp=None;self.recovery=0;self.delta=0.
        self.mode='STOP';self.straight_frames=0;self.offset=None;self.heading=None
    def stop(self,stamp,state):
        self.speed=0.;self.delta=0.;self.stamp=stamp;self.mode='STOP';self.straight_frames=0
        return 0.,0.,state
    def update(self,paths,speed,wide_paths,stamp_ns):
        if not math.isfinite(speed) or not 0<speed<=STRAIGHT_SPEED+1e-9:raise ValueError('accuracy speed must be <=6km/h')
        dt=.03 if self.stamp is None else max(0.,min(.15,(stamp_ns-self.stamp)/1e9))
        self.stamp=stamp_ns;self.offset=None;self.heading=None
        a,y=choose(paths,self.anchor);recover=False
        if a is None:
            if self.anchor is None or self.recovery>=5:return self.stop(stamp_ns,'CENTRAL_PATH_UNCERTAIN')
            # Wide recovery needs a current, unique and consistent observed stripe.
            if any((z:=anchor(b)) is not None and abs(z)<=.20 for b in candidates(paths)):
                return self.stop(stamp_ns,'CENTRAL_PATH_UNCERTAIN')
            a,y=choose(wide_paths,self.anchor)
            if a is None:return self.stop(stamp_ns,'CENTRAL_PATH_UNCERTAIN')
            self.recovery+=1;recover=True
        else:self.anchor=y;self.recovery=0
        wide=matched_wide(a,wide_paths)
        fit=line_fit(a);curves=curve_limits(a)
        bend=any(k>=.35 and d<=.65 for d,k in curves)
        linear=fit is not None and fit[2]<=.010 and fit[3]<=.025 and not bend
        self.straight_frames=self.straight_frames+1 if linear and not recover else 0
        straight=self.straight_frames>=3
        if fit is not None:self.offset,self.heading=fit[:2]
        if straight:
            offset,heading,_,_=fit
            # Heading feedback damps lateral oscillations; low-gain lateral correction.
            raw=2.0*offset+2.0*heading
            goal=math.atan(L*float(np.clip(raw,-MAX_K,MAX_K)))
            cap=speed if wide is not None else min(speed,CORNER_SPEED)
            if abs(offset)>.07 or abs(heading)>.18:cap=min(cap,CORNER_SPEED)
            tau,rate=.10,.9;self.mode='STRAIGHT'
        else:
            tight=any(k>=1.2 and d<=.65 for d,k in curves)
            k=pursuit(a,.50 if tight else .58)
            if k is None:return self.stop(stamp_ns,'LOOKAHEAD_NOT_OBSERVED')
            goal=math.atan(L*k);cap=min(speed,CORNER_SPEED)
            if abs(k)>=.95*MAX_K or abs(y)>.12:cap=min(cap,RECOVERY_SPEED)
            tau,rate=.04,1.5;self.mode='CURVE'
        if wide is not None:
            for d,k in curve_limits(wide):
                cap=min(cap,math.sqrt(CORNER_SPEED**2+2*.9*d))
        if recover:cap=min(cap,RECOVERY_SPEED);self.mode='RECOVERY'
        # Rate limit the physical steering angle, not yaw rate.
        filtered=self.delta+(1-math.exp(-dt/tau))*(goal-self.delta)
        self.delta+=float(np.clip(filtered-self.delta,-rate*dt,rate*dt))
        self.speed=min(cap,self.speed+1.0*dt)
        return self.speed,self.speed*math.tan(self.delta)/L,'RECOVERING_WIDE' if recover else 'TRACKING'
