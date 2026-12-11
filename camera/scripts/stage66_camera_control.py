"""Stage60 steering unchanged; independent camera-only speed scheduling."""
import math
from stage60_camera_control import command as stage60_command,MAX_SPEED as BASE_SPEED,MAX_K
from moving_camera_control import candidates,curve_limits,matched_wide,CAMERA_X
import numpy as np

MAX_SPEED=8./3.6
CORNER_SPEED=6./3.6
BRAKE=1.5
ACCEL=1.5
BUFFER=.20
LATERAL_ACCEL=2.0

def curve_speed(k):
    return min(CORNER_SPEED,math.sqrt(LATERAL_ACCEL/max(abs(k),1e-9)))

def speed_limit(a,wide_paths,k):
    wide=matched_wide(a,wide_paths)
    if wide is None:return min(CORNER_SPEED,curve_speed(k)),False
    support=float(np.linalg.norm(wide[0]+[CAMERA_X,0.])+np.linalg.norm(np.diff(wide,axis=0),axis=1).sum())
    cap=min(MAX_SPEED,math.sqrt(CORNER_SPEED**2+2*BRAKE*max(0.,support-BUFFER)))
    near_curves=curve_limits(a)
    far_curves=curve_limits(wide)
    for d,c in near_curves+far_curves:
        cap=min(cap,math.sqrt(curve_speed(c)**2+2*BRAKE*max(0.,d-BUFFER)))
    # Already on a bend: do not rely on the preview braking distance.
    if abs(k)>=.35:cap=min(cap,curve_speed(k))
    for d,c in near_curves:
        if d<=.35:cap=min(cap,curve_speed(c))
    clear=abs(k)<.20 and not near_curves and not far_curves and support>=1.2
    return cap,clear

class Stage66Controller:
    def __init__(self,baseline=False):
        self.baseline=baseline;self.anchor=None;self.recovery=0
        self.speed=0.;self.stamp=None;self.clear_frames=0;self.mode='STOP'
        self.offset=None;self.heading=None
    def update(self,paths,speed,wide_paths,stamp_ns):
        if not math.isfinite(speed) or not 0<speed<=MAX_SPEED+1e-9:raise ValueError('stage66 max 8km/h')
        # The pinned Stage60 function determines both the lane and curvature.
        # No changes to its 0.55m target, steering gain or acceptance checks.
        base=min(speed,BASE_SPEED)
        v,w,state=stage60_command(paths,base)
        dt=.03 if self.stamp is None else max(0.,min(.15,(stamp_ns-self.stamp)/1e9))
        self.stamp=stamp_ns
        if state!='TRACKING':
            self.speed=0.;self.clear_frames=0;self.mode='STOP'
            return 0.,0.,state
        k=w/v
        a=next(a for a in candidates(paths) if abs(a[0,1])<=.20)
        self.anchor=float(a[0,1])
        if self.baseline:
            self.speed=v;self.mode='STAGE60_FIXED'
            return v,w,state
        cap,clear=speed_limit(a,wide_paths,k)
        self.clear_frames=self.clear_frames+1 if clear else 0
        # A long straight can accelerate after three confirmed frames.
        if self.clear_frames<3:cap=min(cap,CORNER_SPEED)
        self.speed=min(speed,cap,self.speed+ACCEL*dt)
        self.mode='STRAIGHT' if clear else 'CURVE_OR_PREVIEW'
        return self.speed,self.speed*k,state
