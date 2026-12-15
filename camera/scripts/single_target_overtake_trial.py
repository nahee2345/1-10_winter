"""Experimental single-target Gazebo-only forward lane change.
Uses current camera stripes and C1 returns, never pose/map/traffic truth.
No rear visibility certification. Never enable on hardware or multi-traffic.
"""
import math
import numpy as np
from stage60_camera_control import CAMERA_X,MAX_K
from c1_follow_guard import swept_gap,MAX_AGE
from c1_core import FRONT_EXTENT,REAR_EXTENT,CAR_WIDTH

def straight_fit(a):
    a=np.asarray(a,dtype=float)
    if a.ndim!=2 or a.shape[1]!=2 or len(a)<8 or not np.isfinite(a).all():return None
    a=a[np.argsort(a[:,0])]
    a=a[(a[:,0]>=.25)&(a[:,0]<=2.35)]
    if len(a)<8 or a[0,0]>.65 or a[-1,0]<1.70 or np.ptp(a[:,0])<1.10:return None
    k,y=np.polyfit(a[:,0],a[:,1],1)
    if abs(k)>.65 or np.max(np.abs(a[:,1]-(y+k*a[:,0])))>.045:return None
    return float(y),float(k)

def guides(wide):
    result=[]
    for p in wide:
        try:fit=straight_fit(np.asarray(p['points_xy_m'],float)+[CAMERA_X,0.])
        except (KeyError,ValueError,TypeError):continue
        if fit is None:continue
        if not any(abs(fit[0]-q[0])<.035 and abs(fit[1]-q[1])<.06 for q in result):
            result.append(fit)
    return result

def transition(offset,slope):
    # Observed straight stripe plus cubic lateral blend. No global map.
    length=max(.70,min(1.50,1.50*math.sqrt(abs(offset)/.45)))
    x=np.linspace(0.,1.65,67)
    t=np.clip(x/length,0,1);blend=t*t*(3.-2.*t)
    y=(offset+slope*x)*blend
    return np.column_stack((x,y))

def path_clearance(points,path):
    points=np.asarray(points,float)
    if not len(points):return math.inf
    # Signed distance to swept rectangle, including orientation changes.
    h=np.arctan2(np.gradient(path[:,1]),np.gradient(path[:,0]))
    h[0]=0.
    c=np.cos(h)[:,None];s=np.sin(h)[:,None]
    dx=points[None,:,0]-path[:,0,None];dy=points[None,:,1]-path[:,1,None]
    u=c*dx+s*dy;v=-s*dx+c*dy
    du=np.maximum(-REAR_EXTENT-u,u-FRONT_EXTENT);dv=np.abs(v)-CAR_WIDTH/2
    return float(np.min(np.hypot(np.maximum(du,0),np.maximum(dv,0))+np.minimum(np.maximum(du,dv),0)))

def boundaries_visible(yellow,path):
    if yellow is None or len(yellow)<16:return False
    a=np.asarray(yellow,float)
    a=a[(a[:,0]>=.35)&(a[:,0]<=1.35)]
    d=a[:,1]-np.interp(a[:,0],path[:,0],path[:,1])
    for sign in (-1,1):
        b=a[sign*d>.13]
        if len(b)<8 or np.ptp(b[:,0])<.20:return False
    return True

class SingleTargetOvertakeTrial:
    def __init__(self):
        self.phase='FOLLOW';self.last_fit=None;self.path=None;self.last_stamp=None
        self.centered=0;self.started=0;self.changed=0;self.waited=0
        self.reason='FOLLOW';self.commanded_frames=0
    def update(self,v,w,state,*,stamp,wide,follow,yellow,guard,age,delta,previous_speed):
        dt=.03 if self.last_stamp is None else max(0.,min(.1,(stamp-self.last_stamp)/1e9))
        self.last_stamp=stamp;self.path=None
        healthy=guard.valid and 0<=age<=MAX_AGE and -.10<=delta<=MAX_AGE
        if not healthy:
            if self.phase!='FOLLOW':
                self.waited+=1;self.reason='STALE_SCAN';return 0.,0.,'OVERTAKE_WAIT'
            return v,w,state
        fits=guides(wide)
        if self.phase=='FOLLOW':
            self.reason='FOLLOW'
            if follow is None or v<=0:return v,w,state
            current=straight_fit(follow)
            if current is None or abs(current[0])>.10 or abs(current[1])>.15 or abs(w/v)>.35:return v,w,state
            gap=swept_gap(guard.points,w/v,4.,follow)
            if gap is None or not 1.0<=gap<=4.:return v,w,state
            options=[]
            for fit in fits:
                d=fit[0]-current[0]
                if not .32<=abs(d)<=.58 or abs(fit[1]-current[1])>.10:continue
                path=transition(*fit)
                if not boundaries_visible(yellow,path):continue
                if path_clearance(yellow,path)<.025 or path_clearance(guard.points,path)<.13:continue
                options.append((abs(abs(d)-.45),fit,path))
            if not options:
                self.reason='NO_OBSERVED_SAFE_ADJACENT_GUIDE';return v,w,state
            options.sort(key=lambda item:item[0])
            _,self.last_fit,self.path=options[0]
            self.phase='CHANGING';self.started+=1
        else:
            options=[q for q in fits if abs(q[0]-self.last_fit[0])<=.14 and abs(q[1]-self.last_fit[1])<=.20]
            options.sort(key=lambda q:abs(q[0]-self.last_fit[0])+.3*abs(q[1]-self.last_fit[1]))
            if not options:
                self.reason='TARGET_GUIDE_LOST';self.waited+=1;return 0.,0.,'OVERTAKE_WAIT'
            fit=options[0];path=transition(*fit)
            if not boundaries_visible(yellow,path) or path_clearance(yellow,path)<.025 or path_clearance(guard.points,path)<.13:
                self.reason='CANDIDATE_CLEARANCE_UNKNOWN_OR_BLOCKED';self.waited+=1
                return 0.,0.,'OVERTAKE_WAIT'
            self.last_fit=fit;self.path=path
        if self.phase=='CHANGING':
            self.centered=self.centered+1 if abs(self.last_fit[0])<.055 and abs(self.last_fit[1])<.12 else 0
            if self.centered>=5:self.phase='PASSING';self.changed+=1
        # Stay on the new observed stripe. No blind return to the original lane.
        self.reason='TRIAL_'+self.phase
        x=.65;y=float(np.interp(x,self.path[:,0],self.path[:,1]))
        k=float(np.clip(2*y/(x*x+y*y),-MAX_K,MAX_K))
        speed=min(1.20 if self.phase=='CHANGING' else 1.60,max(0.,previous_speed)+.8*dt)
        if speed<=0:return 0.,0.,'OVERTAKE_WAIT'
        self.commanded_frames+=1
        return speed,speed*k,'TRACKING'
    def evidence(self):
        return dict(lidar_lane_change_allowed=bool(self.started),
            lidar_lane_change_scope='SINGLE_TARGET_GAZEBO_ONLY_NO_REAR_CERTIFICATION',
            experimental_overtake_started=self.started,experimental_lane_change_completed=self.changed,
            experimental_overtake_commanded_frames=self.commanded_frames,
            experimental_overtake_wait_frames=self.waited,experimental_overtake_phase=self.phase,
            experimental_overtake_reason=self.reason,return_allowed=False)
