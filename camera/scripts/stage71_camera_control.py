"""Current-frame straight/curve transition blending; unchanged Stage60 corner steering."""
import math
import numpy as np
from stage60_camera_control import command,MAX_SPEED as BASE_SPEED,MAX_K,L
from moving_camera_control import candidates,curve_limits,matched_wide,CAMERA_X
from stage67_camera_control import plan,ACCEL
from stage68_camera_control import straight_fit
MAX_SPEED=11./3.6
NORMAL_SPEED=10./3.6
FALLBACK=8./3.6
FAST_PREVIEW=(MAX_SPEED**2-1.)/3.+.25
STEER_RATE=math.radians(45.)
HOLD_TIME=.12
ENTRY_START=1.25
ENTRY_END=.55
EXIT_BLEND_S=.25

def smoothstep(x):
    x=float(np.clip(x,0.,1.))
    return x*x*(3.-2.*x)

def near_fit(a):
    b=a.copy();b[:,0]+=CAMERA_X
    b=b[(b[:,0]>=.30)&(b[:,0]<=1.10)]
    if len(b)<6 or np.ptp(b[:,0])<.35 or np.any(np.diff(b[:,0])<-.005):return None
    x,idx=np.unique(b[:,0],return_index=True);y=b[idx,1]
    t=np.linspace(x[0],x[-1],11);z=np.interp(t,x,y)
    slope,offset=np.polyfit(t,z,1);res=z-(offset+slope*t)
    if np.max(np.abs(res))>.018 or abs(offset)>.10 or abs(math.atan(slope))>.20:return None
    return float(offset),math.atan(slope)

def straight_curvature(offset,heading,lookahead,refine=False):
    e=math.copysign(max(0.,abs(offset)-.003),offset)
    # Keep lateral restoring gain. Raise heading damping modestly to reduce
    # overshoot, only for a confirmed straight fit; no new corner law.
    gain=2.15 if refine else 1.8
    lateral_gain=1.6
    if refine in (2,3,4,5,6,7,8,9,10,11,12):
        # Preserve R1 around the center. Increase restoring and damping gains
        # together as the fitted deviation grows; no abrupt gain switch.
        blend=smoothstep((abs(offset)-.015)/.025)
        lateral_gain+=.30*blend
        gain+=.20*blend
    if refine in (9,10,11,12):
        # Preserve the R8 small-error region and increase restoring action
        # together with heading damping as the lateral fit moves away.
        recovery=smoothstep((abs(offset)-.018)/.022)
        lateral_gain+=.45*recovery
        gain+=.32*recovery
    if refine in (11,12):
        # Slight additional heading damping near the center, tapered away
        # before the existing R9 larger-error restoration region.
        gain+=.25*(1.-smoothstep((abs(offset)-.010)/.020))
    return float(np.clip(lateral_gain*e/lookahead**2+gain*math.sin(heading)/lookahead,-MAX_K,MAX_K))

def straight_error_cap(offset,heading):
    # Only the current confirmed straight fit; cap never raises planned speed.
    # Avoid slowing a well-centered vehicle.
    error=max(smoothstep((abs(offset)-.025)/.020),
              smoothstep((abs(heading)-math.radians(3))/math.radians(2)))
    return MAX_SPEED+(6.5/3.6-MAX_SPEED)*error

def straight_predictive_cap(offset,heading,previous_speed):
    """Conservative short-horizon drift proxy using only current camera fit.
    Previous command speed is not measured velocity; this is not a braking model.
    Positive line offset and positive line heading imply divergence to the
    opposite side in vehicle coordinates. Never relax the R2 error cap.
    """
    baseline=straight_error_cap(offset,heading)
    drift=max(0.,math.copysign(1.,offset)*math.sin(heading)) if abs(offset)>=.012 else 0.
    projected=abs(offset)+.22*max(0.,min(MAX_SPEED,previous_speed))*drift
    risk=smoothstep((projected-.020)/.025)
    predictive=MAX_SPEED+(6.5/3.6-MAX_SPEED)*risk
    return min(baseline,predictive),projected

def straight_r9_cap(offset,heading,previous_speed):
    """Earlier correction only for confirmed straight fit; never raise R8 cap.
    Current-frame fit and prior command, not ground truth or measured braking.
    """
    base,projected=straight_predictive_cap(offset,heading,previous_speed)
    drift=max(0.,math.copysign(1.,offset)*math.sin(heading)) if abs(offset)>=.012 else 0.
    risk_offset=abs(offset)+.28*max(0.,min(MAX_SPEED,previous_speed))*drift
    risk=smoothstep((risk_offset-.022)/.020)
    cap=MAX_SPEED+(6.5/3.6-MAX_SPEED)*risk
    return min(base,cap),max(projected,risk_offset)

def straight_r10_accel(offset,heading,curvature,preview,confirmed,boundary_confirmed):
    """Command-ramp increase only on a fresh, centered, observed straight.
    Independent of speed caps. No change to the brake model or motor torque.
    """
    if not confirmed or not boundary_confirmed or preview<1.80:return ACCEL
    if abs(curvature)>=.20:return ACCEL
    center=1.-smoothstep((abs(offset)-.010)/.010)
    alignment=1.-smoothstep((abs(heading)-math.radians(1.))/math.radians(1.5))
    return ACCEL+(2.20-ACCEL)*min(center,alignment)

class Stage71Controller:
    def __init__(self,refine=False,*,speed6=False):
        if refine not in (0,1,2,3,4,5,6,7,8,9,10,11,12):raise ValueError('invalid direct refinement')
        self.refine=int(refine)
        self.speed6=bool(speed6)
        self.pace_boost_frames=0
        self.error_cap_mps=None;self.error_limited_frames=0
        self.predicted_offset_m=None;self.predictive_limited_frames=0;self.r9_limited_frames=0
        self.allow_straight_boost=False;self.straight_boost_planned_frames=0;self.accel_limit_mps2=ACCEL
        self.monitor_near=None;self.monitor_wide=None
        self.anchor=None;self.recovery=0;self.speed=0.;self.stamp=None
        self.clear_frames=0;self.straight_frames=0;self.stable_time=0.;self.fast_stable_time=0.
        self.straight=False;self.normal=False;self.fast=False;self.hold_s=0.;self.delta=0.;self.last_fit=None
        self.offset=None;self.heading=None;self.mode='STOP';self.lookahead_m=.55
        self.preview_m=0.;self.speed_limit_mps=0.;self.raw_k=0.;self.mode_reason='START'
        self.blend=0.;self.curve_distance_m=None;self.follow_points=None
        self.early_stable_time=0.;self.early_fast_time=0.;self.early_normal_entries=0;self.early_fast_entries=0
    def reset_straight(self):
        self.straight=False;self.normal=False;self.fast=False;self.straight_frames=0;self.stable_time=0.
        self.fast_stable_time=0.;self.hold_s=0.;self.last_fit=None;self.blend=0.
        self.early_stable_time=0.;self.early_fast_time=0.
    def update(self,paths,speed,wide_paths,stamp_ns):
        if not math.isfinite(speed) or not 0<speed<=MAX_SPEED+1e-9:raise ValueError('invalid stage71 speed')
        self.monitor_near=None;self.monitor_wide=None
        elapsed=.03 if self.stamp is None else (stamp_ns-self.stamp)/1e9
        dt=max(0.,min(.15,elapsed));self.stamp=stamp_ns
        self.offset=None;self.heading=None;self.lookahead_m=.55;self.curve_distance_m=None;self.tight_preview=False;self.error_cap_mps=None;self.predicted_offset_m=None;self.accel_limit_mps2=ACCEL;self.follow_points=None
        if elapsed<=0. or elapsed>.15:self.reset_straight()
        v,w,state=command(paths,min(speed,BASE_SPEED))
        if state!='TRACKING':
            self.reset_straight();self.clear_frames=0;self.speed=0.;self.delta=0.;self.raw_k=0.
            self.mode='STOP';self.mode_reason=state;self.preview_m=0.;self.speed_limit_mps=0.
            return 0.,0.,state
        base_k=w/v;self.raw_k=base_k
        a=next(a for a in candidates(paths) if abs(a[0,1])<=.20)
        self.anchor=float(a[0,1]);wide=matched_wide(a,wide_paths)
        self.monitor_near=a;self.monitor_wide=wide
        if self.refine in (11,12):
            self.follow_points=(wide if wide is not None else a)+[CAMERA_X,0.]
        near_curves=curve_limits(a)
        far_curves=curve_limits(wide) if wide is not None else []
        self.tight_preview=any(k>=1.2 and d<=.65 for d,k in near_curves+far_curves)
        distance=min((d for d,_ in far_curves),default=math.inf)
        self.curve_distance_m=distance if math.isfinite(distance) else None
        bend=bool(near_curves or distance<=ENTRY_END)
        entry=not bend and distance<=ENTRY_START
        fit=None if bend or entry else straight_fit(a,wide)
        relaxed=False
        if bend:
            self.reset_straight()
        elif entry:
            # A fresh, matching straight near prefix permits a distance-based
            # handoff before the curve reaches the normal 55cm target.
            n=near_fit(a)
            if self.straight and wide is not None and n is not None and self.last_fit is not None and abs(n[0]-self.last_fit[0])<=.035 and abs(n[1]-self.last_fit[1])<=math.radians(5):
                fit=n;self.blend=min(self.blend,smoothstep((distance-ENTRY_END)/(ENTRY_START-ENTRY_END)))
                self.hold_s=0.
            else:self.reset_straight()
        elif fit is not None:
            self.straight_frames+=1;self.hold_s=0.
            if self.straight_frames>=3:
                self.straight=True;self.blend=min(1.,self.blend+dt/EXIT_BLEND_S)
        elif self.straight and self.hold_s+dt<=HOLD_TIME+1e-9:
            n=near_fit(a)
            if n is not None and self.last_fit is not None and abs(n[0]-self.last_fit[0])<=.035 and abs(n[1]-self.last_fit[1])<=math.radians(5):
                fit=n;relaxed=True;self.hold_s+=dt
            else:self.reset_straight()
        else:self.reset_straight()
        k=base_k
        transition=self.straight and fit is not None and (entry or self.blend<1.)
        if self.straight and fit is not None:
            self.offset,self.heading=fit;self.last_fit=fit
            self.lookahead_m=float(np.interp(self.speed,[0.,FALLBACK,NORMAL_SPEED,MAX_SPEED],[.85,1.,1.25,1.50]))
            k0=straight_curvature(self.offset,self.heading,self.lookahead_m,
                                  (10 if self.refine in (11,12) and transition else self.refine) if not entry and not relaxed else 0)
            goal=math.atan(L*k0)
            if transition:
                # Blend two CURRENT commands, not the previous corner angle.
                # In particular the straight slew limiter must not retain turn-in.
                base_delta=math.atan(L*base_k)
                self.delta=(1.-self.blend)*base_delta+self.blend*goal
            else:self.delta+=float(np.clip(goal-self.delta,-STEER_RATE*dt,STEER_RATE*dt))
            k=math.tan(self.delta)/L
        else:self.delta=math.atan(L*base_k)
        cap,known,self.mode,self.preview_m=plan(a,wide_paths,k,max_speed=MAX_SPEED,speed6=self.speed6)
        if entry:
            # Do not weaken the existing corner preview speed restriction.
            cap=min(cap,plan(a,wide_paths,base_k,max_speed=MAX_SPEED,speed6=self.speed6)[0])
        self.clear_frames=self.clear_frames+1 if known else 0
        if self.clear_frames<3:cap=min(cap,BASE_SPEED)
        if self.straight and fit is not None:
            self.mode='CORNER_ENTRY' if entry else ('CORNER_EXIT_BLEND' if transition else ('STRAIGHT_HOLD' if relaxed else 'STRAIGHT_STABILIZED'))
            self.mode_reason='ENTRY_BLEND' if entry else ('EXIT_BLEND' if transition else ('NEAR_CONFIRMED' if relaxed else 'WIDE_CONFIRMED'))
            stable=not relaxed and not transition and abs(self.offset)<=.025 and abs(self.heading)<=math.radians(3)
            self.stable_time=self.stable_time+dt if stable else 0.
            if self.refine==12:
                early=stable and known and self.allow_straight_boost and not self.tight_preview and self.preview_m>=1.8 and abs(self.offset)<=.012 and abs(self.heading)<=math.radians(1.5)
                self.early_stable_time=self.early_stable_time+dt if early else 0.
                if not self.normal and self.early_stable_time>=(.25 if self.speed6 else .35) and self.stable_time<.5:
                    self.normal=True;self.early_normal_entries+=1
            if self.stable_time>=.5:self.normal=True
            if relaxed or transition or abs(self.offset)>.035 or abs(self.heading)>math.radians(4):self.normal=False
            if not self.normal:cap=min(cap,FALLBACK)
            if abs(self.offset)>.07 or abs(self.heading)>math.radians(8):cap=min(cap,BASE_SPEED)
            # Entry/exit hysteresis for 11; no relaxation of preview or brake guard.
            fast_ok=not relaxed and not transition and known and self.preview_m>=FAST_PREVIEW and abs(self.offset)<=.020 and abs(self.heading)<=math.radians(2.5)
            self.fast_stable_time=self.fast_stable_time+dt if fast_ok else 0.
            if self.refine==12:
                early_fast=fast_ok and self.allow_straight_boost and not self.tight_preview and abs(self.offset)<=.012 and abs(self.heading)<=math.radians(1.5)
                self.early_fast_time=self.early_fast_time+dt if early_fast else 0.
                if not self.fast and self.early_fast_time>=(.35 if self.speed6 else .50) and self.fast_stable_time<.7:
                    self.fast=True;self.early_fast_entries+=1
            if self.fast_stable_time>=.7:self.fast=True
            if relaxed or transition or not known or self.preview_m<FAST_PREVIEW or abs(self.offset)>.025 or abs(self.heading)>math.radians(3):self.fast=False
            if not self.fast:cap=min(cap,NORMAL_SPEED)
            if self.refine in (2,3,4,5,6,7,8,9,10,11,12) and not relaxed and not transition:
                self.error_cap_mps=straight_error_cap(self.offset,self.heading)
                if self.refine in (3,4,5,6,7,8,9,10,11,12):
                    previous_cap=self.error_cap_mps
                    self.error_cap_mps,self.predicted_offset_m=straight_predictive_cap(
                        self.offset,self.heading,self.speed)
                    if self.error_cap_mps<min(speed,cap,previous_cap)-1e-9:
                        self.predictive_limited_frames+=1
                if self.refine in (9,10,11,12):
                    old=self.error_cap_mps
                    self.error_cap_mps,self.predicted_offset_m=straight_r9_cap(self.offset,self.heading,self.speed)
                    if self.error_cap_mps<min(speed,cap,old)-1e-9:self.r9_limited_frames+=1
                if self.error_cap_mps<min(speed,cap):self.error_limited_frames+=1
                cap=min(cap,self.error_cap_mps)
        else:
            self.mode_reason='BEND' if bend else 'STRAIGHT_UNCONFIRMED'
            cap=min(cap,FALLBACK)
        self.speed_limit_mps=min(speed,cap)
        if self.refine in (10,11,12) and self.mode=='STRAIGHT_STABILIZED' and known and self.clear_frames>=3 and not self.tight_preview and 0<elapsed<=.15:
            self.accel_limit_mps2=straight_r10_accel(self.offset,self.heading,k,self.preview_m,True,self.allow_straight_boost)
        # Accelerate earlier only after a currently observed, centered exit
        # or straight. Retain the same geometric speed cap and brake model.
        if self.speed6 and self.refine==12 and known and self.clear_frames>=3 and self.allow_straight_boost and not self.tight_preview and 0<elapsed<=.15:
            if self.straight and fit is not None and not entry and not relaxed and self.preview_m>=1.8 and abs(self.offset)<=.018 and abs(self.heading)<=math.radians(2.) and abs(k)<.20:
                self.accel_limit_mps2=max(self.accel_limit_mps2,2.50)
                self.pace_boost_frames+=1
        old_ramp=min(self.speed_limit_mps,self.speed+ACCEL*dt)
        self.speed=min(self.speed_limit_mps,self.speed+self.accel_limit_mps2*dt)
        if self.speed>old_ramp+1e-9:self.straight_boost_planned_frames+=1
        return self.speed,self.speed*k,state
