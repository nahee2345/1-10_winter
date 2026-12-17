"""Simulation-only supervisor; pose is used for termination, never steering."""
import math
import os
import numpy as np
from scipy.spatial import cKDTree
from stage60_camera_control import command
from moving_camera_control import candidates
from stage67_camera_control import plan

class PoseRecoveryGate:
    """Wall-clock watchdog with hysteresis; no relaxation of freshness limit."""
    def __init__(self):
        self.started=None;self.good_since=None;self.good_stamp=None;self.first_good_stamp=None
        self.samples=0
    def update(self,now,ready,age_ns,stamp):
        fresh=ready and 0<=age_ns<=150_000_000
        if self.started is None:
            if fresh:return 'READY'
            self.started=now;self.good_since=None;self.samples=0
            return 'WAIT'
        if now-self.started>=2.:return 'TIMEOUT'
        if not ready or not 0<=age_ns<=100_000_000 or (self.good_stamp is not None and stamp<self.good_stamp):
            self.good_since=None;self.good_stamp=None;self.first_good_stamp=None;self.samples=0
            return 'WAIT'
        if self.good_since is None:
            self.good_since=now;self.first_good_stamp=stamp;self.good_stamp=stamp;self.samples=1
        elif stamp>self.good_stamp:
            self.good_stamp=stamp;self.samples+=1
        if now-self.good_since>=.25 and self.samples>=3 and stamp-self.first_good_stamp>=100_000_000:
            self.started=None;self.good_since=None;self.good_stamp=None;self.first_good_stamp=None;self.samples=0
            return 'RECOVERED'
        return 'WAIT'

class TrialMonitor:
    # Conservative provisional rectangular envelope of the bumperless vehicle,
    # relative to the rear axle. Not a certified collision/mesh footprint.
    X_MIN=-.12
    X_MAX=.38
    HALF_WIDTH=.12
    def __init__(self,root):
        from evaluate_track100m import Reference
        self.center=Reference(np.loadtxt(root/'road_center_reference.csv',delimiter=',',skiprows=1))
        self.variable=(root/'variable_reference.csv').is_file()
        self.ref=self.center if self.variable else Reference(np.loadtxt(root/'lane_reference.csv',delimiter=',',skiprows=1))
        if self.variable:
            self.bounds=np.loadtxt(root/'variable_reference.csv',delimiter=',',skiprows=1)[:,2:4]
            if len(self.bounds)!=len(self.center.p):raise ValueError('boundary length mismatch')
        self.required_laps=int(os.environ.get('TT02_REQUIRED_LAPS','2'))
        self.last=None;self.progress=0.;self.min_clearance=math.inf
        self.pose_count=0;self.last_stamp=None
        xs=np.linspace(self.X_MIN,self.X_MAX,51);ys=np.linspace(-self.HALF_WIDTH,self.HALF_WIDTH,25)
        self.points=np.vstack((np.column_stack((xs,np.full_like(xs,-self.HALF_WIDTH))),
                               np.column_stack((xs,np.full_like(xs,self.HALF_WIDTH))),
                               np.column_stack((np.full_like(ys,self.X_MIN),ys)),
                               np.column_stack((np.full_like(ys,self.X_MAX),ys))))
    def update(self,x,y,yaw,stamp):
        if self.last_stamp is not None and stamp<=self.last_stamp:return None
        self.last_stamp=stamp
        s,_,_,_,_=self.ref.project([[x,y]]);s=float(s[0])
        if self.last is not None:self.progress+=(s-self.last+self.ref.lap/2)%self.ref.lap-self.ref.lap/2
        self.last=s;self.pose_count+=1
        c=math.cos(yaw);sn=math.sin(yaw)
        xy=self.points@np.array([[c,sn],[-sn,c]])+[x,y]
        station,e,signed,_,_=self.center.project(xy)
        # Signed distance to actual variable inner yellow edges along local
        # reference normal. Approximate sampled envelope, not mesh collision.
        if self.variable:
            right=np.interp(station,self.center.s,np.r_[self.bounds[:,0],self.bounds[0,0]])
            left=np.interp(station,self.center.s,np.r_[self.bounds[:,1],self.bounds[0,1]])
            clearance=float(np.minimum(signed-right,left-signed).min())-.005
        else:clearance=.675-float(e.max())-.005
        self.min_clearance=min(self.min_clearance,clearance)
        if clearance<=0:return 'YELLOW_BOUNDARY_ENVELOPE'
        if self.progress>=self.required_laps*self.ref.lap:return 'TWO_LAPS' if self.required_laps==2 else 'TEN_LAPS'
        return None
    def evidence(self):
        return dict(supervisor_pose_samples=self.pose_count,supervisor_progress_m=self.progress,
                    min_yellow_clearance_m=self.min_clearance if self.pose_count else None,
                    envelope_m=[self.X_MIN,self.X_MAX,self.HALF_WIDTH],yellow_invasion_test='sampled provisional envelope; 5mm margin; variable normal-section bounds' if self.variable else 'sampled provisional envelope; 5mm margin')

def recover_current_wide(wide_paths,last_anchor,speed):
    # Only fresh, unique, currently observed path; never repeat old steering.
    if last_anchor is None:return None
    pool=[]
    for p in wide_paths:
        a=np.asarray(p.get('points_xy_m',[]),float)
        if a.ndim!=2 or a.shape[1]!=2 or len(a)<4 or not np.isfinite(a).all():continue
        if a[0,0]>.45 or abs(a[0,1]-last_anchor)>.08:continue
        pool.append(p)
    if len(pool)!=1:return None
    v,w,state=command(pool,min(speed,.30))
    if state!='TRACKING' or v<=0:return None
    a=candidates(pool)[0]
    cap,known,_,_=plan(a,wide_paths,w/v,max_speed=.30)
    if not known or cap<=0:return None
    v2=min(v,cap)
    return v2,w/v*v2
