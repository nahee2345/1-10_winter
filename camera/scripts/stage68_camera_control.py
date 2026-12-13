"""Stage67 speed plan, Stage60 corners, confirmed-straight steering only."""
import math
import numpy as np
from stage60_camera_control import command as stage60_command, MAX_SPEED as BASE_SPEED, MAX_K
from moving_camera_control import candidates, curve_limits, matched_wide, CAMERA_X
from stage67_camera_control import MAX_SPEED, ACCEL, plan

STRAIGHT_FALLBACK=8./3.6
FAST_SPEED=11./3.6
FAST_PREVIEW=(FAST_SPEED**2-1.)/(2*1.5)+.25

def straight_fit(a, wide, cached=None):
    if wide is None:return None
    near,far=cached if cached is not None else (curve_limits(a),curve_limits(wide))
    if near or any(d<=1.25 for d,_ in far):
        return None
    b=wide.copy(); b[:,0]+=CAMERA_X
    b=b[(b[:,0]>=.30)&(b[:,0]<=1.35)]
    if len(b)<6 or np.ptp(b[:,0])<.75 or b[-1,0]<1.20:
        return None
    # Equal longitudinal weighting, not pixel/skeleton sampling density.
    if np.any(np.diff(b[:,0])<-.005):return None
    x,idx=np.unique(b[:,0],return_index=True); y=b[idx,1]
    t=np.linspace(x[0],x[-1],17); z=np.interp(t,x,y)
    slope,offset=np.polyfit(t,z,1)
    residual=z-(offset+slope*t)
    if np.sqrt(np.mean(residual**2))>.010 or max(abs(residual))>.025:return None
    near=a.copy();near[:,0]+=CAMERA_X
    near=near[near[:,0]<=1.20]
    if len(near)<4 or np.max(np.abs(near[:,1]-(offset+slope*near[:,0])))>.035:return None
    heading=math.atan(slope)
    if abs(offset)>.15 or abs(heading)>.30:return None
    return float(offset),heading

class Stage68Controller:
    def __init__(self,fast=False):
        self.fast=fast;self.max_speed=FAST_SPEED if fast else MAX_SPEED
        self.fast_stable_time=0.
        self.anchor=None;self.recovery=0;self.speed=0.;self.stamp=None
        self.clear_frames=0;self.straight_frames=0;self.stable_time=0.
        self.mode='STOP';self.offset=None;self.heading=None
        self.preview_m=0.;self.speed_limit_mps=0.;self.lookahead_m=.55
    def update(self,paths,speed,wide_paths,stamp_ns):
        if not math.isfinite(speed) or not 0<speed<=self.max_speed+1e-9:raise ValueError('invalid straight speed for profile')
        dt=.03 if self.stamp is None else max(0.,min(.15,(stamp_ns-self.stamp)/1e9))
        self.stamp=stamp_ns;self.offset=None;self.heading=None;self.lookahead_m=.55
        v,w,state=stage60_command(paths,min(speed,BASE_SPEED))
        if state!='TRACKING':
            self.speed=0.;self.clear_frames=0;self.straight_frames=0;self.stable_time=0.;self.fast_stable_time=0.
            self.mode='STOP';self.preview_m=0.;self.speed_limit_mps=0.
            return 0.,0.,state
        k=w/v
        a=next(a for a in candidates(paths) if abs(a[0,1])<=.20)
        self.anchor=float(a[0,1]);wide=matched_wide(a,wide_paths)
        fit=straight_fit(a,wide)
        self.straight_frames=self.straight_frames+1 if fit is not None else 0
        # No filter, hysteresis or changed steering in bends. Exit straight immediately.
        if self.straight_frames>=3:
            self.offset,self.heading=fit
            self.lookahead_m=float(np.interp(self.speed,[0.,8./3.6,MAX_SPEED,FAST_SPEED],[.85,1.,1.15,1.30]))
            # Multi-point line fit; equivalent small-error pure pursuit with longer preview.
            k=float(np.clip(2*self.offset/self.lookahead_m**2+2*math.sin(self.heading)/self.lookahead_m,-MAX_K,MAX_K))
        cap,known,self.mode,self.preview_m=plan(a,wide_paths,k,max_speed=self.max_speed)
        self.clear_frames=self.clear_frames+1 if known else 0
        if self.clear_frames<3:cap=min(cap,BASE_SPEED)
        if self.straight_frames>=3:
            self.mode='STRAIGHT_STABILIZED'
            stable=abs(self.offset)<=.025 and abs(self.heading)<=math.radians(3)
            self.stable_time=self.stable_time+dt if stable else 0.
            if self.stable_time<.5:cap=min(cap,STRAIGHT_FALLBACK)
            if abs(self.offset)>.07 or abs(self.heading)>math.radians(8):cap=min(cap,BASE_SPEED)
        else:
            self.stable_time=0.
            cap=min(cap,STRAIGHT_FALLBACK)
        if self.fast:
            fast_ok=(self.straight_frames>=3 and known and self.preview_m>=FAST_PREVIEW
                     and abs(self.offset)<=.020 and abs(self.heading)<=math.radians(2.5))
            self.fast_stable_time=self.fast_stable_time+dt if fast_ok else 0.
            if self.fast_stable_time<.7:cap=min(cap,MAX_SPEED)
        self.speed_limit_mps=min(speed,cap)
        self.speed=min(self.speed_limit_mps,self.speed+ACCEL*dt)
        return self.speed,self.speed*k,state
