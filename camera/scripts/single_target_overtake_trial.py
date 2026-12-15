"""Experimental single-target Gazebo-only forward lane change.
Uses current camera stripes and C1 returns, never pose/map/traffic truth.
No rear visibility certification. Never enable on hardware or multi-traffic.
"""
import math
import numpy as np
from stage60_camera_control import CAMERA_X,MAX_K
from c1_follow_guard import swept_gap,MAX_AGE
from c1_core import FRONT_EXTENT,REAR_EXTENT,CAR_WIDTH

def straight_fit(a,min_end=1.70):
    a=np.asarray(a,dtype=float)
    if a.ndim!=2 or a.shape[1]!=2 or len(a)<8 or not np.isfinite(a).all():return None
    a=a[np.argsort(a[:,0])]
    a=a[(a[:,0]>=.25)&(a[:,0]<=2.35)]
    if len(a)<8 or a[0,0]>.65 or a[-1,0]<min_end or np.ptp(a[:,0])<min(1.10,min_end-.45):return None
    k,y=np.polyfit(a[:,0],a[:,1],1)
    if abs(k)>.65 or np.max(np.abs(a[:,1]-(y+k*a[:,0])))>.045:return None
    return float(y),float(k)

def guides(wide,min_end=1.70):
    result=[]
    for p in wide:
        try:fit=straight_fit(np.asarray(p['points_xy_m'],float)+[CAMERA_X,0.],min_end)
        except (KeyError,ValueError,TypeError):continue
        if fit is None:continue
        if not any(abs(fit[0]-q[0])<.035 and abs(fit[1]-q[1])<.06 for q in result):
            result.append(fit)
    return result

def transition(offset,slope,horizon=1.65):
    # Observed straight stripe plus cubic lateral blend. No global map.
    length=max(.70,min(1.50,1.50*math.sqrt(abs(offset)/.45)))
    x=np.linspace(0.,horizon,max(2,round(horizon/.025)+1))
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

def boundaries_visible(yellow,path,required=2):
    if yellow is None or len(yellow)<16:return False
    a=np.asarray(yellow,float)
    a=a[(a[:,0]>=.35)&(a[:,0]<=min(1.35,path[-1,0]))]
    d=a[:,1]-np.interp(a[:,0],path[:,0],path[:,1])
    sides=0
    for sign in (-1,1):
        b=a[sign*d>.13]
        if len(b)>=8 and np.ptp(b[:,0])>=.20:sides+=1
    return sides>=required

class SingleTargetOvertakeTrial:
    # Only for the scripted 3 km/h single target. Command-based progress is
    # an unverified proxy, NOT rear visibility or measured ego velocity.
    TARGET_MAX=1.0
    EGO_FACTOR=.80
    RETURN_FRONT_LIMIT=-REAR_EXTENT-.10-.15
    def __init__(self):
        self.phase='FOLLOW';self.last_fit=None;self.path=None;self.last_stamp=None
        self.centered=0;self.started=0;self.changed=0;self.waited=0
        self.reason='FOLLOW';self.commanded_frames=0
        self.side=0;self.spacing=.45;self.front_proxy=None;self.side_scans=0
        self.last_scan=None;self.return_started=0;self.return_completed=0
    def wait(self,reason):
        self.waited+=1;self.reason=reason
        return 0.,0.,'OVERTAKE_WAIT'
    def safe(self,path,yellow,guard,required=2):
        return (boundaries_visible(yellow,path,required) and
                path_clearance(yellow,path)>=.025 and path_clearance(guard.points,path)>=.13)
    def progress(self,fit,guard,dt,previous_speed):
        # After an actual adjacent-side observation, estimate a conservative
        # front-position proxy. Missing returns alone never certify passage.
        if self.last_scan==guard.seq:return
        self.last_scan=guard.seq
        a=guard.points
        if not len(a):return
        original=fit[0]-self.side*self.spacing+fit[1]*a[:,0]
        side=(np.abs(a[:,1]-original)<=.17)&(a[:,0]>=-.35)&(a[:,0]<=3.)
        p=a[side]
        if len(p)>=3 and float(p[:,0].min())<=.65:
            self.side_scans+=1
            # Visible surface can be the rear or a side; add full envelope
            # length and extra uncertainty rather than assuming its identity.
            self.front_proxy=float(p[:,0].max())+.55
        elif len(p)>=3 and self.front_proxy is not None:
            self.front_proxy=max(self.front_proxy,float(p[:,0].max())+.55)
    def update(self,v,w,state,*,stamp,wide,follow,yellow,guard,age,delta,previous_speed,near=()):
        raw_dt=.03 if self.last_stamp is None else (stamp-self.last_stamp)/1e9
        dt=max(0.,min(.10,raw_dt))
        self.last_stamp=stamp;self.path=None
        healthy=guard.valid and 0<=age<=MAX_AGE and -.10<=delta<=MAX_AGE
        if not healthy:
            if self.phase!='FOLLOW':
                self.front_proxy=None;self.side_scans=0
                return self.wait('STALE_SCAN')
            return v,w,state
        if raw_dt>.15 or raw_dt<0:
            self.front_proxy=None;self.side_scans=0
        if self.front_proxy is not None and self.phase in ('PASSING','RETURNING'):
            # Count closing motion even when the current guide is temporarily lost.
            # No forward credit after a missed frame or during a stopped command.
            self.front_proxy+=(self.TARGET_MAX-self.EGO_FACTOR*max(0.,previous_speed))*dt
        fits=guides(wide)
        if self.phase=='RETURN_COMPLETE':self.phase='FOLLOW'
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
                if self.safe(path,yellow,guard):
                    options.append((abs(abs(d)-.45),fit,path,d))
            if not options:
                self.reason='NO_OBSERVED_SAFE_ADJACENT_GUIDE';return v,w,state
            options.sort(key=lambda item:item[0])
            _,self.last_fit,self.path,d=options[0]
            self.side=1 if d>0 else -1;self.spacing=abs(d)
            self.phase='CHANGING';self.started+=1;self.centered=0
            self.front_proxy=None;self.side_scans=0;self.last_scan=None
        else:
            # Prefer the same wide stripe; if the long fit disappears, use
            # fresh near support, never switch to an unrelated adjacent stripe.
            def matching(pool):
                return sorted((q for q in pool if abs(q[0]-self.last_fit[0])<=.14 and abs(q[1]-self.last_fit[1])<=.25),
                              key=lambda q:abs(q[0]-self.last_fit[0])+.3*abs(q[1]-self.last_fit[1]))
            options=matching(fits);short=False
            if not options:
                options=matching(guides(list(wide)+list(near),.90));short=True
            if not options:return self.wait('TARGET_GUIDE_LOST')
            fit=options[0]
            path=transition(*fit,horizon=.90 if short else 1.65)
            if not self.safe(path,yellow,guard,required=1):
                return self.wait('CANDIDATE_CLEARANCE_UNKNOWN_OR_BLOCKED')
            self.last_fit=fit;self.path=path
            if self.phase in ('CHANGING','PASSING'):
                if abs(fit[1])<=.15 and self.phase=='PASSING' and not short:
                    self.progress(fit,guard,dt,previous_speed)
                elif self.phase=='CHANGING':
                    # Record side observations but do not credit forward progress
                    # during the lateral maneuver.
                    self.progress(fit,guard,0.,0.)
                else:
                    self.front_proxy=None;self.side_scans=0
            if self.phase=='PASSING' and not short and abs(fit[0])<.08 and abs(fit[1])<.12:
                if self.side_scans>=2 and self.front_proxy is not None and self.front_proxy<=self.RETURN_FRONT_LIMIT:
                    returns=[]
                    for q in fits:
                        d=q[0]-fit[0]
                        if not .32<=-self.side*d<=.58 or abs(q[1]-fit[1])>.10:continue
                        path=transition(*q)
                        if self.safe(path,yellow,guard):returns.append((abs(abs(d)-self.spacing),q,path))
                    if returns:
                        returns.sort(key=lambda z:z[0])
                        _,self.last_fit,self.path=returns[0]
                        self.phase='RETURNING';self.return_started+=1;self.centered=0
            elif self.phase=='RETURNING':
                if self.front_proxy is None:return self.wait('RETURN_PROGRESS_UNKNOWN')
                if self.front_proxy> -REAR_EXTENT-.10:
                    return self.wait('RETURN_REAR_MARGIN_PROXY_LOST')
        if self.phase in ('CHANGING','RETURNING'):
            self.centered=self.centered+1 if abs(self.last_fit[0])<.055 and abs(self.last_fit[1])<.12 else 0
            if self.centered>=5:
                if self.phase=='CHANGING':
                    self.phase='PASSING';self.changed+=1
                else:
                    # Keep this frame on the observed original guide; the next
                    # frame returns control to ordinary camera tracking.
                    self.phase='RETURN_COMPLETE';self.return_completed+=1
        self.reason='TRIAL_'+self.phase
        x=.65;y=float(np.interp(x,self.path[:,0],self.path[:,1]))
        k=float(np.clip(2*y/(x*x+y*y),-MAX_K,MAX_K))
        limit=1.85 if self.phase=='PASSING' else 1.20
        if self.path[-1,0]<1.0:limit=min(limit,.60)
        speed=min(limit,max(0.,previous_speed)+.8*dt)
        if speed<=0:return self.wait('WAIT_SPEED_RAMP')
        self.commanded_frames+=1
        return speed,speed*k,'TRACKING'
    def evidence(self):
        return dict(lidar_lane_change_allowed=bool(self.started),
            lidar_lane_change_scope='SINGLE_TARGET_GAZEBO_ONLY_NO_REAR_CERTIFICATION',
            experimental_overtake_started=self.started,experimental_lane_change_completed=self.changed,
            experimental_overtake_commanded_frames=self.commanded_frames,
            experimental_overtake_wait_frames=self.waited,experimental_overtake_phase=self.phase,
            experimental_overtake_reason=self.reason,experimental_return_started=self.return_started,
            experimental_return_completed=self.return_completed,
            return_progress_source='SIDE_SCAN_AND_UNVERIFIED_COMMAND_PROXY',
            return_allowed=False)
