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

def clearance(points,k,horizon):
    # Constant-curvature candidate rear-axle path, sampled every <= 6cm.
    # Positive clearance is distance outside the rectangle; negative is overlap.
    s=np.linspace(0.,horizon,max(2,int(math.ceil(horizon/.06))+1))
    t=k*s
    x=s if abs(k)<1e-8 else np.sin(t)/k
    y=np.zeros_like(s) if abs(k)<1e-8 else (1-np.cos(t))/k
    dx=points[None,:,0]-x[:,None];dy=points[None,:,1]-y[:,None]
    c=np.cos(t)[:,None];sn=np.sin(t)[:,None]
    u=c*dx+sn*dy;v=-sn*dx+c*dy
    du=np.maximum(X_MIN-u,u-X_MAX);dv=np.abs(v)-HALF_WIDTH
    d=np.hypot(np.maximum(du,0),np.maximum(dv,0))+np.minimum(np.maximum(du,dv),0)
    return float(d.min())-MARGIN

class YellowGuard:
    def __init__(self):
        self.adjusted=0;self.slowed=0;self.stopped=0;self.unobserved=0
        self.clearance=None;self.reason='NOT_USED'
    def apply(self,v,w,state,points,initial_clearance=None):
        self.clearance=None;self.reason='NO_MOVING_PATH'
        if v<=0:return v,w,state
        if len(points)<8:
            self.unobserved+=1;self.reason='YELLOW_UNOBSERVED'
            return v,w,state
        k=w/v
        # 0.4-0.8m forward check, not a full braking-distance certificate.
        horizon=float(np.clip(.28+.20*v,.40,.80))
        current=clearance(points,k,horizon) if initial_clearance is None else initial_clearance
        self.clearance=current
        self.reason='YELLOW_CLEAR'
        if current>=TARGET:return v,w,state
        # Limited steering changes; no arbitrary branch or blind path extension.
        best=(current,k)
        choices=[k]+[float(np.clip(k+dk,-MAX_K,MAX_K)) for dk in (-.18,.18,-.36,.36,-.54,.54)]
        for q in choices[1:]:
            d=clearance(points,q,horizon)
            if d>best[0]+.004:best=(d,q)
            if best[0]>=TARGET:break
        d,q=best;self.clearance=d
        crawl=False
        if d<=0:
            # If the full preview is unsafe, try only a short, observed crawl
            # corridor. Never proceed when the currently observed envelope overlaps.
            short=[(clearance(points,q,.25),q) for q in choices]
            d,q=max(short,key=lambda item:item[0]);self.clearance=d
            if d<TARGET:
                self.stopped+=1;self.reason='YELLOW_PREDICTED_OVERLAP'
                return 0.,0.,'YELLOW_PATH_UNSAFE'
            crawl=True
        if q!=k:self.adjusted+=1;self.reason='YELLOW_STEER_GUARD'
        # Keep original plan cap; cautious approach if a correction is needed.
        cap=min(v,.30 if crawl else (1.40 if d>=TARGET else .85))
        if crawl:self.reason='YELLOW_SHORT_CRAWL'
        if abs(q)>=.35:cap=min(cap,curve_speed(q))
        if cap<v:self.slowed+=1
        return cap,cap*q,state
    def evidence(self):
        return dict(yellow_guard_adjusted_frames=self.adjusted,yellow_guard_slowed_frames=self.slowed,
                    yellow_guard_stop_frames=self.stopped,yellow_unobserved_frames=self.unobserved)
