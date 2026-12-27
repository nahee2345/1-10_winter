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

def yellow_points(mask,res):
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
    take=(x<=1.55)&(np.abs(y)<=.85)
    return np.column_stack((x[take],y[take]))

def observed_points(scales,near_res,wide_res):
    a=yellow_points(scales[0]['result']['yellow'],near_res)
    if len(scales)<2:return a
    b=yellow_points(scales[1]['result']['yellow'],wide_res)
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
        self.final_vetoes=0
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
    def final_observed_gate(self,v,w,state,points,previous_speed):
        """Veto the final ten-target simulation command, without re-steering.

        The previous accepted command is only a provisional speed proxy.
        A slowdown request does not instantly remove existing momentum.
        Check current observed yellow on the actual outgoing curvature over
        the larger of the ordinary preview and a provisional braking preview.
        The preview is bounded to local camera geometry, not proof of
        stopping distance, unseen boundary clearance, or real-car safety.
        """
        if v<=0:return v,w,state
        a=np.asarray(points,float) if points is not None else np.empty((0,2))
        if (not all(map(math.isfinite,(v,w,previous_speed))) or previous_speed<0.
                or a.ndim!=2 or a.shape[1]!=2 or len(a)<8 or not np.isfinite(a).all()):
            self.reason='YELLOW_FINAL_UNOBSERVED'
            self.clearance=None
        else:
            speed=max(v,previous_speed)
            # Same provisional reaction/braking constants as maneuver recovery.
            # 1.10 m rear-axle preview leaves room for the .38 m front extent
            # within the observed-yellow raster's 1.55 m forward limit.
            horizon=max(float(np.clip(.28+.20*v,.40,.80)),
                        min(1.10,.35*speed+speed*speed/3.+.15))
            d=clearance(a,w/v,horizon,cap=.12,step=.025)
            if d>0.:return v,w,state
            self.reason='YELLOW_FINAL_PREDICTED_OVERLAP'
            self.clearance=d
        self.final_vetoes+=1;self.stopped+=1
        return 0.,0.,'YELLOW_PATH_UNSAFE'
    def evidence(self):
        return dict(yellow_guard_adjusted_frames=self.adjusted,yellow_guard_slowed_frames=self.slowed,
                    yellow_guard_stop_frames=self.stopped,yellow_unobserved_frames=self.unobserved,yellow_guard_target_m=self.target,yellow_guard_refined=self.refine,yellow_pace_correction_frames=self.pace_correction_frames,
                    yellow_guard_final_veto_frames=self.final_vetoes)
