"""Stage60 steering; conservative visibility-limited variable speed only."""
import math
import numpy as np
from stage60_camera_control import command as stage60_command,MAX_SPEED as BASE_SPEED
from moving_camera_control import candidates,curve_limits,matched_wide,CAMERA_X
MAX_SPEED=10./3.6
CORNER_MAX=7./3.6
OBSERVED_PACE_CORNER_MAX=7.2/3.6
OBSERVED_PACE_CORNER_SUPPORT=1.50
OBSERVED_PACE_CORNER_AY_FACTOR=1.25
BRAKE=1.5
ACCEL=1.5
MARGIN=.25
TIGHT_SPEED=3.6/3.6

def curve_speed(k,*,speed6=False,observed_corner=False):
    r=1./max(abs(k),1e-9)
    # Preserve Stage66 tight-curve envelope; gradually raise wider-curve limits.
    ay=float(np.interp(r,[.55,.95,1.40],[2.,2.5,2.7]))
    # A modest increase is restricted to the opt-in, sensor-gated pace
    # profile on a uniquely matched, sufficiently long current wide guide.
    # The limited-view and final yellow correction calls keep their old cap.
    if speed6 and observed_corner:
        return min(OBSERVED_PACE_CORNER_MAX,math.sqrt(ay*OBSERVED_PACE_CORNER_AY_FACTOR*r))
    if speed6:ay*=1.15
    return min(CORNER_MAX,math.sqrt(ay*r))

def plan(a,wide_paths,k,max_speed=MAX_SPEED,*,speed6=False):
    near=curve_limits(a)
    wide=matched_wide(a,wide_paths)
    if wide is None:
        cap=min(BASE_SPEED,curve_speed(k,speed6=speed6))
        for d,c in near:
            cap=min(cap,math.sqrt(curve_speed(c,speed6=speed6)**2+2*BRAKE*max(0.,d-MARGIN)))
            if d<=.35:cap=min(cap,curve_speed(c,speed6=speed6))
        return cap,False,'LIMITED_VIEW',0.
    support=float(np.linalg.norm(wide[0]+[CAMERA_X,0.])+np.linalg.norm(np.diff(wide,axis=0),axis=1).sum())
    # At the end of observed road, assume a possible 50cm bend.
    cap=min(max_speed,math.sqrt(TIGHT_SPEED**2+2*BRAKE*max(0.,support-MARGIN)))
    far=curve_limits(wide)
    observed_corner=bool(speed6 and support>=OBSERVED_PACE_CORNER_SUPPORT)
    for d,c in near+far:
        cap=min(cap,math.sqrt(curve_speed(c,speed6=speed6,observed_corner=observed_corner)**2+2*BRAKE*max(0.,d-MARGIN)))
    if abs(k)>=.35:cap=min(cap,curve_speed(k,speed6=speed6,observed_corner=observed_corner))
    for d,c in near+far:
        if d<=.35:cap=min(cap,curve_speed(c,speed6=speed6,observed_corner=observed_corner))
    clear=abs(k)<.20 and not near and not far
    return cap,True,'STRAIGHT' if clear else 'CURVE_OR_PREVIEW',support

class Stage67Controller:
    def __init__(self):
        self.anchor=None;self.recovery=0;self.speed=0.;self.stamp=None
        self.clear_frames=0;self.mode='STOP';self.offset=None;self.heading=None
        self.preview_m=0.;self.speed_limit_mps=0.
    def update(self,paths,speed,wide_paths,stamp_ns):
        if not math.isfinite(speed) or not 0<speed<=MAX_SPEED+1e-9:raise ValueError('stage67 max 10km/h')
        v,w,state=stage60_command(paths,min(speed,BASE_SPEED))
        dt=.03 if self.stamp is None else max(0.,min(.15,(stamp_ns-self.stamp)/1e9))
        self.stamp=stamp_ns
        if state!='TRACKING':
            self.speed=0.;self.clear_frames=0;self.mode='STOP';self.preview_m=0.;self.speed_limit_mps=0.
            return 0.,0.,state
        k=w/v
        a=next(a for a in candidates(paths) if abs(a[0,1])<=.20)
        self.anchor=float(a[0,1])
        cap,known,self.mode,self.preview_m=plan(a,wide_paths,k)
        self.clear_frames=self.clear_frames+1 if known else 0
        if self.clear_frames<3:cap=min(cap,BASE_SPEED)
        self.speed_limit_mps=min(speed,cap)
        self.speed=min(self.speed_limit_mps,self.speed+ACCEL*dt)
        return self.speed,self.speed*k,state
