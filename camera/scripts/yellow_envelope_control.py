"""Camera-only observed-yellow swept-envelope guard (experimental).
Uses already-filtered BEV pixels. No map, pose, or future ground truth.
Only observed front-side geometry is checked; blind areas are not certified.
"""
import math
import cv2
import numpy as np
from stage60_camera_control import MAX_K,CAMERA_X
from stage67_camera_control import curve_speed

X_MIN=-.12
X_MAX=.38
HALF_WIDTH=.12
MARGIN=.012  # includes raster sampling allowance; independent of trial supervisor
TARGET=.025

def yellow_points(mask,res,*,lateral_limit=.85):
    # At 1cm spacing, retain occupancy from each small cell. INTER_AREA
    # averages integer-sized cells; for binary 255 masks, one pixel survives.
    stride=max(1,round(.01/res))
    h,w=mask.shape
    r0=max(0,h-int(math.ceil(1.45/res)))
    a=mask[r0:,:]
    hh=(a.shape[0]//stride)*stride;ww=(w//stride)*stride
    if not hh or not ww:return np.empty((0,2))
    occupied=cv2.resize(a[:hh,:ww],(ww//stride,hh//stride),interpolation=cv2.INTER_AREA)
    r,c=np.nonzero(occupied)
    x=(h-r0-(r+.5)*stride)*res+CAMERA_X
    y=(w/2-(c+.5)*stride)*res
    take=(x<=1.55)&(np.abs(y)<=lateral_limit)
    return np.column_stack((x[take],y[take]))

def observed_points(scales,near_res,wide_res,*,wide_edges=False):
    a=yellow_points(scales[0]['result']['yellow'],near_res)
    if len(scales)<2:return a
    # Keep actually observed outer edges on three-lane straights. Do not
    # infer the far edge from lane width or extend the camera view.
    b=yellow_points(scales[1]['result']['yellow'],wide_res,lateral_limit=1.5 if wide_edges else .85)
    # Near raster is more precise; wide adds support outside the near view.
    b=b[(b[:,0]>.85)|(np.abs(b[:,1])>.74)]
    return np.vstack((a,b))

def visible_near_boundary(points):
    a=points[(points[:,0]>=.25)&(points[:,0]<=1.1)&(np.abs(points[:,1])<=.65)]
    return len(a)>=8 and np.ptp(a[:,0])>=.15

def clearance(points,k,horizon,cap=None,step=.06):
    # Constant-curvature candidate rear-axle path, sampled every <= 6cm.
    # Positive clearance is distance outside the rectangle; negative is overlap.
    s=np.linspace(0.,horizon,max(2,int(math.ceil(horizon/step))+1))
    t=k*s
    x=s if abs(k)<1e-8 else np.sin(t)/k
    y=np.zeros_like(s) if abs(k)<1e-8 else (1-np.cos(t))/k
    c=np.cos(t)[:,None];sn=np.sin(t)[:,None]
    if cap is not None:
        # Exact rejection for all sample clearances below cap. Retain every
        # point that could be within cap + margin of any swept rectangle.
        corners=np.array([[X_MIN,-HALF_WIDTH],[X_MIN,HALF_WIDTH],[X_MAX,-HALF_WIDTH],[X_MAX,HALF_WIDTH]])
        xx=x[:,None]+c*corners[:,0]-sn*corners[:,1]
        yy=y[:,None]+sn*corners[:,0]+c*corners[:,1]
        pad=cap+MARGIN
        keep=(points[:,0]>=xx.min()-pad)&(points[:,0]<=xx.max()+pad)&(points[:,1]>=yy.min()-pad)&(points[:,1]<=yy.max()+pad)
        points=points[keep]
        if not len(points):return float(cap)
    dx=points[None,:,0]-x[:,None];dy=points[None,:,1]-y[:,None]
    u=c*dx+sn*dy;v=-sn*dx+c*dy
    du=np.maximum(X_MIN-u,u-X_MAX);dv=np.abs(v)-HALF_WIDTH
    d=np.hypot(np.maximum(du,0),np.maximum(dv,0))+np.minimum(np.maximum(du,dv),0)
    result=float(d.min())-MARGIN
    return min(result,cap) if cap is not None else result

def supported_correction(points,k,horizon):
    """Require observed yellow on both sides along the longer checked arc.
    This is a local geometry check, not a full stopping-distance certificate.
    """
    a=np.asarray(points,float)
    if a.ndim!=2 or a.shape[1]!=2 or not np.isfinite(a).all():return False
    for s in (.35,horizon):
        t=k*s
        x=s if abs(k)<1e-8 else math.sin(t)/k
        y=0. if abs(k)<1e-8 else (1-math.cos(t))/k
        dx=a[:,0]-x;dy=a[:,1]-y
        u=math.cos(t)*dx+math.sin(t)*dy
        v=-math.sin(t)*dx+math.cos(t)*dy
        for side in (-1,1):
            if np.count_nonzero((np.abs(u)<=.20)&(side*v>=.15)&(side*v<=.85))<4:return False
    return True

class YellowGuard:
    def __init__(self,refine=False,*,speed6=False):
        self.refine=bool(refine);self.target=.035 if refine else TARGET
        self.adjusted=0;self.slowed=0;self.stopped=0;self.unobserved=0
        self.speed6=bool(speed6);self.pace_correction_frames=0
        self.clearance=None;self.reason='NOT_USED'
    def distance(self,points,k,horizon):
        return clearance(points,k,horizon,cap=.12,step=.04) if self.refine else clearance(points,k,horizon)
    def apply(self,v,w,state,points):
        self.clearance=None;self.reason='NO_MOVING_PATH'
        if v<=0:return v,w,state
        if len(points)<8:
            self.unobserved+=1;self.reason='YELLOW_UNOBSERVED'
            return v,w,state
        k=w/v
        # 0.4-0.8m forward check, not a full braking-distance certificate.
        horizon=float(np.clip(.28+.20*v,.40,.80))
        current=self.distance(points,k,horizon);self.clearance=current
        self.reason='YELLOW_CLEAR'
        if current>=self.target:return v,w,state
        # Limited steering changes; no arbitrary branch or blind path extension.
        best=(current,k)
        choices=[k]+[float(np.clip(k+dk,-MAX_K,MAX_K)) for dk in (-.18,.18,-.36,.36,-.54,.54)]
        for q in choices[1:]:
            d=self.distance(points,q,horizon)
            if d>best[0]+.004:best=(d,q)
            if best[0]>=self.target:break
        d,q=best;self.clearance=d
        crawl=False
        if d<=0:
            # If the full preview is unsafe, try only a short, observed crawl
            # corridor. Never proceed when the currently observed envelope overlaps.
            short=[(self.distance(points,q,.25),q) for q in choices]
            d,q=max(short,key=lambda item:item[0]);self.clearance=d
            if d<self.target:
                self.stopped+=1;self.reason='YELLOW_PREDICTED_OVERLAP'
                return 0.,0.,'YELLOW_PATH_UNSAFE'
            crawl=True
        if q!=k:self.adjusted+=1;self.reason='YELLOW_STEER_GUARD'
        # Keep original plan cap; cautious approach if a correction is needed.
        cap=min(v,.30 if crawl else (1.40 if d>=self.target else .85))
        if crawl:self.reason='YELLOW_SHORT_CRAWL'
        if abs(q)>=.35:cap=min(cap,curve_speed(q,speed6=self.speed6))
        # Do not turn a slight, well-observed steering correction into a
        # fixed 5.04 km/h slowdown. Retain the original cap if uncertain.
        if self.speed6 and not crawl and d>=self.target and abs(q-k)<=.36+1e-9:
            h=min(1.10,max(.80,.28+.30*v))
            if supported_correction(points,q,h) and self.distance(points,q,h)>=.055:
                candidate=min(v,1.95,curve_speed(q,speed6=True)) if abs(q)>=.35 else min(v,1.95)
                if candidate>cap:
                    cap=candidate;self.pace_correction_frames+=1
        if cap<v:self.slowed+=1
        return cap,cap*q,state
    def evidence(self):
        return dict(yellow_guard_adjusted_frames=self.adjusted,yellow_guard_slowed_frames=self.slowed,
                    yellow_guard_stop_frames=self.stopped,yellow_unobserved_frames=self.unobserved,yellow_guard_target_m=self.target,yellow_guard_refined=self.refine,yellow_pace_correction_frames=self.pace_correction_frames)


# Opt-in Gazebo comparison. The active C1 gate already assumes this braking
# rate and reaction interval. These are provisional model assumptions, NOT
# measured actuator guarantees. Keep the zero-command behavior unchanged.
STOP_BRAKE=1.5
STOP_REACTION=.25
STOP_STEP=.025
STOP_PAD=.035+MARGIN
SIDE_BRAKE_TRIGGER_GAP=.35
SIDE_BRAKE_HOLD_NS=250_000_000

def _straight_stop_conflict(points,horizon):
    # Exact swept rectangle along a straight rear-axle path; no future
    # observations are inferred from absent pixels.
    x,y=points.T
    hit=(np.abs(y)<=HALF_WIDTH+STOP_PAD)&(x>=X_MIN-STOP_PAD)&(x<=horizon+X_MAX+STOP_PAD)
    if not hit.any():return None
    return max(0.,float(x[hit].min())-X_MAX-STOP_PAD)

def _turn_stop_conflict(points,k,horizon,turn_distance):
    # Sample a turn continuing for turn_distance then straightening.
    # The full-turn and partial-turn hypotheses cover additional possible
    # brake trajectories, but are not continuous-time dynamics certification.
    if abs(k)<1e-9 or turn_distance<=1e-9:return _straight_stop_conflict(points,horizon)
    s=np.linspace(0.,horizon,max(2,int(math.ceil(horizon/STOP_STEP))+1))
    a=np.minimum(s,turn_distance)
    t=k*a
    rest=s-a
    x=np.sin(t)/k+rest*np.cos(t)
    y=(1-np.cos(t))/k+rest*np.sin(t)
    # Add sampling allowance to the rectangular corridor. Broad-phase bounds
    # include all possibly intersecting padded rectangles.
    pad=STOP_PAD+.5*STOP_STEP*(1.+abs(k)*math.hypot(X_MAX,HALF_WIDTH))
    radius=math.hypot(max(-X_MIN,X_MAX)+pad,HALF_WIDTH+pad)
    keep=(points[:,0]>=x.min()-radius)&(points[:,0]<=x.max()+radius)&(points[:,1]>=y.min()-radius)&(points[:,1]<=y.max()+radius)
    p=points[keep]
    if not len(p):return None
    dx=p[None,:,0]-x[:,None];dy=p[None,:,1]-y[:,None]
    c=np.cos(t)[:,None];sn=np.sin(t)[:,None]
    u=c*dx+sn*dy;v=-sn*dx+c*dy
    hit=((u>=X_MIN-pad)&(u<=X_MAX+pad)&(np.abs(v)<=HALF_WIDTH+pad)).any(axis=1)
    return float(s[np.flatnonzero(hit)[0]]) if hit.any() else None

def observed_brake_conflict(points,k,previous_k,speed,reaction):
    """Earliest observed yellow conflict under alternative stopping paths.

    Check a straightened stop, retained steering and steering that straightens
    after the reaction interval. Only currently observed yellow can constrain
    the command; no guarantee of visibility or collision-free motion.
    """
    a=np.asarray(points,float)
    if a.ndim!=2 or a.shape[1]!=2 or len(a)<8 or not np.isfinite(a).all():return None,None
    horizon=max(.20,speed*reaction+speed*speed/(2*STOP_BRAKE))
    best=_straight_stop_conflict(a,horizon);reason='STRAIGHTENED_STOP' if best is not None else None
    curves=[k]
    if abs(previous_k-k)>.15:curves.append(previous_k)
    for q in curves:
        if abs(q)<.12:continue
        # Avoid predicting a full circle from a local constant-curvature fit.
        limit=min(horizon,math.pi/(2*abs(q)))
        for arc,label in ((limit,'RETAINED_STEER'),(min(limit,speed*reaction),'STEER_THEN_STRAIGHT')):
            check_to=min(horizon,best) if best is not None else horizon
            if check_to<=0.:break
            hit=_turn_stop_conflict(a,q,check_to,min(arc,check_to))
            if hit is not None and (best is None or hit<best):
                best,reason=hit,label
    return best,reason

class BrakeEnvelopeGuard:
    """Additional speed-only gate for the experimental ten-target simulation.

    The accepted-command speed history is a conservative provisional proxy,
    not measured speed. In particular a zero target command does not reset
    residual-speed memory. No pose or scripted traffic truth is consumed.
    """
    def __init__(self):
        self.speed_proxy=0.;self.last_stamp=None;self.last_k=0.
        self.reason='NOT_USED';self.conflict=None;self.path_kind=None;self.cap=None
        self.limited=0;self.stopped=0;self.overspeed=0;self.unknown=0
        self.last_side_stamp=None;self.side_gap=None;self.active_frames=0
    def apply(self,v,w,state,points,stamp,previous_speed,age_s=0.,*,lidar_points=None,lidar_valid=False):
        dt=0. if self.last_stamp is None else max(0.,min(.15,(stamp-self.last_stamp)/1e9))
        self.last_stamp=stamp
        self.speed_proxy=max(0.,previous_speed,self.speed_proxy-STOP_BRAKE*dt)
        self.reason='NO_MOVING_PATH';self.conflict=None;self.path_kind=None;self.cap=None;self.side_gap=None
        # The added stop-envelope cap is intentionally restricted to close
        # visible lateral traffic on curves. A global straightened-stop check
        # can needlessly stop a centered vehicle in every sharp bend.
        if lidar_valid and lidar_points is not None:
            p=np.asarray(lidar_points,float)
            if p.ndim==2 and p.shape[1]==2 and len(p) and np.isfinite(p).all():
                x,y=p.T
                side=(x>=X_MIN-.10)&(x<=X_MAX+.45)&(np.abs(y)>=HALF_WIDTH)
                if side.any():
                    self.side_gap=float(np.abs(y[side]).min()-HALF_WIDTH)
                    if self.side_gap<=SIDE_BRAKE_TRIGGER_GAP:self.last_side_stamp=stamp
        if v<=0:return v,w,state
        if not np.isfinite([v,w,previous_speed,age_s]).all():
            self.reason='INVALID_BRAKE_INPUT';self.stopped+=1
            return 0.,0.,'YELLOW_BRAKE_ENVELOPE_STOP'
        k=w/v
        close_side=self.last_side_stamp is not None and 0<=stamp-self.last_side_stamp<=SIDE_BRAKE_HOLD_NS
        if not close_side or max(abs(k),abs(self.last_k))<.20:
            self.reason='BRAKE_ENVELOPE_INACTIVE';return v,w,state
        self.active_frames+=1
        reaction=STOP_REACTION+min(.15,max(0.,age_s))
        speed=max(v,self.speed_proxy)
        self.conflict,self.path_kind=observed_brake_conflict(points,k,self.last_k,speed,reaction)
        if self.conflict is None:
            self.reason='NO_OBSERVED_BRAKE_CONFLICT_UNKNOWN';self.unknown+=1
            return v,w,state
        dist=max(0.,self.conflict-STOP_STEP)
        self.cap=max(0.,math.sqrt((STOP_BRAKE*reaction)**2+2*STOP_BRAKE*dist)-STOP_BRAKE*reaction)
        if self.speed_proxy>self.cap+.10:
            self.overspeed+=1
            self.reason='BRAKE_ENVELOPE_OVERSPEED'
            self.stopped+=1
            return 0.,0.,'YELLOW_BRAKE_ENVELOPE_STOP'
        cap=min(v,self.cap)
        if cap<=.05:
            self.reason='BRAKE_ENVELOPE_STOP';self.stopped+=1
            return 0.,0.,'YELLOW_BRAKE_ENVELOPE_STOP'
        if cap<v-1e-9:self.reason='BRAKE_ENVELOPE_SPEED_CAP';self.limited+=1
        else:self.reason='BRAKE_ENVELOPE_WITHIN_CAP'
        return cap,cap*k,state
    def confirm(self,v,w):
        if v>0:
            self.speed_proxy=max(self.speed_proxy,v)
            self.last_k=w/v
    def evidence(self):
        return dict(yellow_brake_envelope_enabled=True,
                    yellow_brake_envelope_scope='OBSERVED_CLOSE_SIDE_TRAFFIC_CURVE_GAZEBO_COMMAND_PROXY_NO_CONTINUOUS_CERTIFICATION',
                    yellow_brake_envelope_side_trigger_m=SIDE_BRAKE_TRIGGER_GAP,
                    yellow_brake_envelope_active_frames=self.active_frames,
                    yellow_brake_envelope_assumed_brake_mps2=STOP_BRAKE,
                    yellow_brake_envelope_reaction_s=STOP_REACTION,
                    yellow_brake_envelope_limited_frames=self.limited,
                    yellow_brake_envelope_stopped_frames=self.stopped,
                    yellow_brake_envelope_overspeed_frames=self.overspeed,
                    yellow_brake_envelope_unknown_frames=self.unknown)
