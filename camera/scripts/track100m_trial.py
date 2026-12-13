"""Simulation-only supervisor; pose is used for termination, never steering."""
import math
import numpy as np
from scipy.spatial import cKDTree
from stage60_camera_control import command
from moving_camera_control import candidates
from stage67_camera_control import plan

class TrialMonitor:
    # Conservative provisional rectangular envelope of the bumperless vehicle,
    # relative to the rear axle. Not a certified collision/mesh footprint.
    X_MIN=-.12
    X_MAX=.38
    HALF_WIDTH=.12
    def __init__(self,root):
        from evaluate_track100m import Reference
        self.ref=Reference(np.loadtxt(root/'lane_reference.csv',delimiter=',',skiprows=1))
        self.center=Reference(np.loadtxt(root/'road_center_reference.csv',delimiter=',',skiprows=1))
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
        _,e,_,_,_=self.center.project(xy)
        # Inner edge of the yellow stripe is 0.675m from the centerline.
        # 5mm sampling margin is conservative, not exact contact detection.
        clearance=.675-float(e.max())-.005
        self.min_clearance=min(self.min_clearance,clearance)
        if clearance<=0:return 'YELLOW_BOUNDARY_ENVELOPE'
        if self.progress>=2*self.ref.lap:return 'TWO_LAPS'
        return None
    def evidence(self):
        return dict(supervisor_pose_samples=self.pose_count,supervisor_progress_m=self.progress,
                    min_yellow_clearance_m=self.min_clearance if self.pose_count else None,
                    envelope_m=[self.X_MIN,self.X_MAX,self.HALF_WIDTH],yellow_invasion_test='sampled provisional envelope; 5mm margin')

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
