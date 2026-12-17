"""Experimental current-return braking gate. No odometry, map or truth.
Only reduces a camera command; no overtaking or free-space authorization.
The upstream rear mask is provisional; real C1 rolling scans need deskew.
"""
import math,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'lidar_native'))
from c1_core import Scan,FRONT_EXTENT,REAR_EXTENT,CAR_WIDTH
from c1_tracking import decode,Pose,DEFAULT_MASK,blocked
BRAKE=1.5
REACTION=.25
MAX_AGE=.20
PAD=.045
STEP=.025
SAFETY_GAP=.10
STOP_MARGIN=.05
# Only the pinned simulation hardware-c1 model c94ae0d: power proxy
# center (.185,.020,.055), size (.070,.050,.035), intersects scan z=.0713.
# Relative to sensor (.225,0), its near edge is x=-.005m, y=-.005..+.045.
# Mask the analytically occluded rays, including the original rear mask.
# Masked returns remain UNKNOWN; this is NOT a measured real C1 mask.
POWER_MASK=(math.atan2(.045,-.005),math.atan2(-.005,-.005)%(2*math.pi))
SIM_MASK=DEFAULT_MASK+(POWER_MASK,)

def swept_gap(points,k,horizon,follow=None,*,lateral_pad=PAD):
    """Sample the commanded arc and current observed camera guide.
    Return earliest padded footprint overlap, or None (unknown, NOT clear).
    Camera guide is in rear-axle coordinates; no invented continuation.
    """
    if not len(points):return None
    s=np.linspace(0.,horizon,max(2,int(math.ceil(horizon/STEP))+1))
    t=k*s
    x=s if abs(k)<1e-8 else np.sin(t)/k
    y=np.zeros_like(s) if abs(k)<1e-8 else (1-np.cos(t))/k
    def first(x,y,t,s):
        # Exact broad-phase rejection: every padded footprint lies inside
        # this expanded AABB, independent of yaw. No removal of possible hits.
        radius=math.hypot(max(REAR_EXTENT,FRONT_EXTENT)+PAD,CAR_WIDTH/2+lateral_pad)
        keep=(points[:,0]>=x.min()-radius)&(points[:,0]<=x.max()+radius)&(points[:,1]>=y.min()-radius)&(points[:,1]<=y.max()+radius)
        nearby=points[keep]
        if not len(nearby):return None
        dx=nearby[None,:,0]-x[:,None];dy=nearby[None,:,1]-y[:,None]
        c=np.cos(t)[:,None];sn=np.sin(t)[:,None]
        u=c*dx+sn*dy;z=-sn*dx+c*dy
        hit=((u>=-REAR_EXTENT-PAD)&(u<=FRONT_EXTENT+PAD)&(np.abs(z)<=CAR_WIDTH/2+lateral_pad)).any(axis=1)
        return float(s[np.flatnonzero(hit)[0]]) if hit.any() else None
    # Constant current steering is only a short-horizon hypothesis; do not
    # project a full circle beyond a tight bend.
    keep=np.abs(t)<=math.pi/2+1e-9
    best=first(x[keep],y[keep],t[keep],s[keep])
    if follow is not None:
        a=np.asarray(follow,dtype=float)
        if a.ndim==2 and a.shape[1]==2 and len(a)>=2 and np.isfinite(a).all() and .05<=a[0,0]<=.65 and abs(a[0,1])<=.25:
            a=np.vstack(([0.,0.],a))
            ds=np.linalg.norm(np.diff(a,axis=0),axis=1);dist=np.r_[0.,np.cumsum(ds)]
            idx=np.r_[True,ds>1e-6];a=a[idx];dist=dist[idx]
            if len(a)>=2:
                end=min(horizon,float(dist[-1]));q=np.linspace(0.,end,max(2,int(math.ceil(end/STEP))+1))
                xx=np.interp(q,dist,a[:,0]);yy=np.interp(q,dist,a[:,1])
                theta=np.arctan2(np.gradient(yy),np.gradient(xx))
                theta[0]=0.
                other=first(xx,yy,theta,q)
                if other is not None:best=other if best is None else min(best,other)
    return best

class ScanRecoveryGate:
    """Stop on any stale scan; require a short fresh sequence after dropout.
    Uses wall clock for outage timing and distinct scan IDs for recovery.
    """
    def __init__(self):
        self.paused=False;self.first_good=None;self.last_seq=None;self.samples=0
        self.events=0;self.recovered=0;self.wait_frames=0
    def update(self,now,guard,age,delta):
        healthy=guard.valid and 0<=age<=MAX_AGE and -.10<=delta<=MAX_AGE
        if not healthy:
            if not self.paused:self.events+=1
            self.paused=True;self.first_good=None;self.last_seq=None;self.samples=0
            self.wait_frames+=1;return 'LOST'
        if not self.paused:return 'READY'
        if self.first_good is None:self.first_good=now
        if guard.seq!=self.last_seq:
            self.last_seq=guard.seq;self.samples+=1
        if self.samples>=2 and now-self.first_good>=.10:
            self.paused=False;self.recovered+=1;return 'RECOVERED'
        self.wait_frames+=1;return 'WAIT'

def straight_pace_geometry(paths,wide_paths):
    """Current unique near/wide stripe, centered and straight over >=2.8 m.
    Used only to exclude nonconflicting lateral returns from the optional pace gate.
    The final C1 swept-footprint check still receives ALL points.
    """
    from moving_camera_control import candidates,matched_wide,CAMERA_X
    pool=[a for a in candidates(paths) if abs(a[0,1])<=.20]
    if len(pool)!=1:return None
    a=pool[0];b=matched_wide(a,wide_paths)
    if b is None:return None
    b=b.copy();b[:,0]+=CAMERA_X
    if b[0,0]>.50 or b[-1,0]<2.80 or np.any(np.diff(b[:,0])<-.005):return None
    x=b[:,0];y=b[:,1]
    if np.ptp(x)<2.30:return None
    slope,offset=np.polyfit(x,y,1)
    if abs(slope)>.035 or abs(offset)>.025 or np.max(np.abs(y-(offset+slope*x)))>.035:return None
    near=a+[CAMERA_X,0.]
    if np.max(np.abs(near[:,1]-(offset+slope*near[:,0])))>.035:return None
    return float(offset),float(slope)

def straight_pace_support(paths,wide_paths):
    return straight_pace_geometry(paths,wide_paths) is not None

def supported_pace_horizon(points,paths,wide_paths,previous_speed):
    """Extra optional pace eligibility, not a braking or visibility verdict.

    Bound the next command by the Stage71 maximum pace acceleration (2.5
    m/s^2 over the permitted 150 ms update) plus a conservative full
    reaction/brake envelope. Use only the current uniquely matched camera
    stripe; insufficient support, nearby rear risk or any swept conflict
    keeps baseline pace. The actual final command still uses ALL returns.
    """
    if previous_speed is None or not math.isfinite(previous_speed) or not 0.<=previous_speed<=11./3.6+1e-6:
        return False,'SPEED_UNKNOWN'
    from moving_camera_control import candidates,matched_wide,CAMERA_X,MAX_K
    p=np.asarray(points,float).reshape(-1,2)
    if not np.isfinite(p).all():return False,'INVALID_POINTS'
    if np.any((p[:,0]<-REAR_EXTENT)&(np.linalg.norm(p,axis=1)<=1.5)):
        return False,'NEAR_REAR'
    next_speed=min(11./3.6,previous_speed+2.5*.15)
    horizon=max(.65,next_speed*(REACTION+.15)+next_speed**2/(2*BRAKE)+SAFETY_GAP+STOP_MARGIN+PAD+STEP)
    pool=[a for a in candidates(paths) if abs(a[0,1])<=.15]
    if len(pool)!=1:return False,'PATH_UNKNOWN'
    a=pool[0];b=matched_wide(a,wide_paths)
    if b is None or len(b)<8:return False,'PATH_UNKNOWN'
    b=b+[CAMERA_X,0.]
    a=a+[CAMERA_X,0.]
    if not .05<=b[0,0]<=.50 or abs(b[0,1])>.15 or np.any(np.diff(b[:,0])<-.025):
        return False,'PATH_UNKNOWN'
    if np.min(np.linalg.norm(b-a[-1],axis=1))>.075:
        return False,'NEAR_WIDE_DISAGREE'
    ds=np.linalg.norm(np.diff(b,axis=0),axis=1)
    if np.max(ds)>.20:return False,'PATH_DISCONTINUITY'
    b=b[np.r_[True,ds>1e-6]]
    if len(b)<8:return False,'PATH_UNKNOWN'
    ds=np.linalg.norm(np.diff(np.vstack(([0.,0.],b)),axis=0),axis=1)
    dist=np.r_[0.,np.cumsum(ds)]
    if dist[-1]<horizon+.05:return False,'HORIZON_UNSUPPORTED'
    # Reject discontinuous lateral reversals and impossible path headings.
    angles=np.arctan2(np.diff(b[:,1]),np.diff(b[:,0]))
    if np.any(np.abs(np.diff(np.unwrap(angles)))>.30):return False,'PATH_DISCONTINUITY'
    guide=np.vstack(([0.,0.],b))
    # A conservative short current steering hypothesis plus the observed
    # guide. Never extrapolate a missing stripe to permit a speed increment.
    x=float(np.interp(.55,dist,guide[:,0]));y=float(np.interp(.55,dist,guide[:,1]))
    if x<=.20 or abs(y)>.35:return False,'PATH_UNKNOWN'
    k=2*y/max(x*x+y*y,1e-9)
    if abs(k)>MAX_K:return False,'PATH_UNKNOWN'
    if swept_gap(p,k,horizon,b,lateral_pad=SAFETY_GAP+STEP+.035) is not None:
        return False,'HORIZON_CONFLICT'
    return True,'OBSERVED_HORIZON_NONCONFLICTING'

class PaceEligibility:
    """Opt-in speed increment gate; absence of returns never certifies rear safety.
    Keep the proven baseline near observed traffic, during maneuvers and
    across sensor discontinuities. Only relax pace on stable observed scans.
    """
    def __init__(self):
        self.enabled_frames=0;self.blocked_frames=0
        self.reason_counts={};self.lateral_ignored_frames=0;self.parallel_side_ignored_frames=0
        self.horizon_ignored_frames=0;self.horizon_reason_counts={}
        self.reset_observation()
    def reset_observation(self):
        # Drop eligibility after a fault, but retain whole-run evidence.
        self.quiet_since=None;self.last_stamp=None;self.last_seq=None;self.scans=0
        self.reason='WAIT'
    def update(self,stamp,guard,age,delta,phase,paths=(),wide_paths=(),*,previous_speed=None):
        fresh=guard.valid and 0<=age<=.15 and -.10<=delta<=.15
        continuous=self.last_stamp is None or 0<stamp-self.last_stamp<=150_000_000
        self.last_stamp=stamp
        points=guard.points
        close=False
        if len(points):
            local=points[np.linalg.norm(points,axis=1)<=4.0]
            close=bool(len(local))
            if close and fresh and continuous and phase=='FOLLOW':
                # Only the optional pace increment is relaxed. Every point
                # remains available to the final C1 brake and SideRiskMemory.
                # Close rear returns and unsupported forward space still veto.
                x,y=local.T
                distance=np.linalg.norm(local,axis=1)
                rear=(x<=-REAR_EXTENT-SAFETY_GAP-.30)
                supported_lateral=(x>0.)&(x<=2.80)&(np.abs(y)>.55)
                distant_lateral=(x>0.)&(np.abs(y)>1.1)
                baseline=(distance>1.5)&(rear|supported_lateral|distant_lateral)
                # Cheap rejection before the near/wide fit. Only parallel,
                # observed side points alongside a supported straight qualify.
                supported=(x>=-REAR_EXTENT)&(x<=2.80)&(np.abs(y)>CAR_WIDTH/2+SAFETY_GAP+STEP)
                if (baseline|supported).all():
                    fit=straight_pace_geometry(paths,wide_paths)
                    if fit is not None:
                        offset,slope=fit
                        # Include supported fit residual and yaw footprint.
                        # This is NOT a free-space or lane-change authorization.
                        half=CAR_WIDTH/2+SAFETY_GAP+STEP+.035+abs(slope)*max(FRONT_EXTENT,REAR_EXTENT)
                        parallel=supported&(np.abs(y-offset-slope*x)>half)
                        if (baseline|parallel).all():
                            close=False;self.lateral_ignored_frames+=1
                            self.parallel_side_ignored_frames+=int(np.any(parallel&~baseline))
                if close and previous_speed is not None:
                    # A return outside a supported near-term braking envelope
                    # need not disable the optional camera pace profile.
                    # This does NOT bypass any final braking or side-risk gate.
                    clear,reason=supported_pace_horizon(points,paths,wide_paths,previous_speed)
                    self.horizon_reason_counts[reason]=self.horizon_reason_counts.get(reason,0)+1
                    if clear:
                        close=False;self.horizon_ignored_frames+=1
        if not fresh or not continuous or phase!='FOLLOW' or close:
            self.quiet_since=None;self.last_seq=None;self.scans=0
            self.reason='SENSOR' if not fresh or not continuous else 'MANEUVER' if phase!='FOLLOW' else 'OBSERVED_TRAFFIC'
            self.blocked_frames+=1;self.reason_counts[self.reason]=self.reason_counts.get(self.reason,0)+1;return False
        if self.quiet_since is None:self.quiet_since=stamp
        if self.last_seq!=guard.seq:
            self.last_seq=guard.seq;self.scans+=1
        allowed=self.scans>=3 and stamp-self.quiet_since>=800_000_000
        self.reason='ELIGIBLE_OBSERVED_ONLY' if allowed else 'STABILIZING'
        self.enabled_frames+=int(allowed);self.blocked_frames+=int(not allowed)
        self.reason_counts[self.reason]=self.reason_counts.get(self.reason,0)+1
        return allowed

class C1FollowGuard:
    def __init__(self):
        self.seq=0;self.points=np.empty((0,2));self.valid=False
        self.reason='LIDAR_WAIT';self.gap=None;self.cap=None
        self.near_clearance=None;self.near_stops=0
        self.scan_updates=0;self.slowed=0;self.stopped=0;self.stale=0;self.unknown=0
        self.scan_reason='WAIT';self.masked_count=0;self.bad_count=0;self.near_invalid_count=0;self.raw_ranges=None;self.angles=None
    def ingest(self,seq,stamp_ns,angles,ranges):
        if seq==self.seq:return
        self.seq=seq;self.valid=False;self.points=np.empty((0,2))
        self.scan_reason='GEOMETRY';self.masked_count=0;self.bad_count=0;self.near_invalid_count=0
        self.raw_ranges=None;self.angles=None
        if len(ranges)!=500 or not all(map(math.isfinite,angles)) or angles[1]<=0:return
        if abs(angles[1]*500-2*math.pi)>1e-3:return
        r=np.asarray(ranges,dtype=float)
        self.raw_ranges=r.copy();self.angles=tuple(angles)
        masked=np.array([blocked(angles[0]+i*angles[1],SIM_MASK) for i in range(len(r))],dtype=bool)
        self.masked_count=int(masked.sum())
        # Count invalid measurements only in the unmasked region. A
        # below-minimum return outside self occlusion is still a hazard.
        near_bad=(np.isneginf(r)|(np.isfinite(r)&(r<.05-1e-5)))&~masked
        self.near_invalid_count=int(near_bad.sum())
        bad=(np.isnan(r)|np.isneginf(r)|(np.isfinite(r)&((r<.05-1e-5)|(r>12.+1e-5))))&~masked
        self.bad_count=int(bad.sum())
        if self.near_invalid_count:
            self.scan_reason='UNMASKED_NEAR_INVALID';return
        if self.bad_count/max(1,len(r)-self.masked_count)>.10:
            self.scan_reason='RANGE_CORRUPTION';return
        scan=Scan(tuple(r),float(angles[0]),float(angles[1]),stamp_ns/1e9)
        pose=Pose(0.,0.,0.)
        frame=decode(scan,pose,pose,acquisition_s=0.,mask=SIM_MASK)
        self.points=np.array([p for group in frame.clusters for p in group.points],dtype=float).reshape(-1,2)
        self.valid=True;self.scan_updates+=1;self.scan_reason='VALID'
    def apply(self,v,w,state,age_s,stamp_delta_s,follow=None,previous_speed=0.):
        self.gap=None;self.cap=None;self.near_clearance=None
        if not self.valid or not 0<=age_s<=MAX_AGE or not -.10<=stamp_delta_s<=MAX_AGE:
            self.reason='LIDAR_STALE_OR_INVALID';self.stale+=1
            if v>0:self.stopped+=1
            return 0.,0.,'LIDAR_UNAVAILABLE'
        # Protect the immediate observed footprint in every visible direction,
        # including lateral points during a merge. The rear mask is still unknown.
        if len(self.points):
            p=self.points
            du=np.maximum(np.maximum(-REAR_EXTENT-p[:,0],p[:,0]-FRONT_EXTENT),0.)
            dv=np.maximum(np.abs(p[:,1])-CAR_WIDTH/2,0.)
            self.near_clearance=float(np.min(np.hypot(du,dv)))
            if v>0 and self.near_clearance<SAFETY_GAP:
                self.cap=0.;self.gap=0.;self.near_stops+=1;self.stopped+=1
                self.reason='LIDAR_OBSERVED_STOP'
                return 0.,0.,'LIDAR_OBSTACLE_STOP'
        if v<=0:
            self.reason='NO_MOVING_CAMERA_PATH';return v,w,state
        k=w/v
        # Use prior accepted command as a conservative proxy, NOT measured
        # speed. Age adds to reaction budget; braking remains provisional.
        speed=max(v,previous_speed)
        reaction=REACTION+max(age_s,stamp_delta_s,0.)
        horizon=min(6.0,max(.5,speed*reaction+speed*speed/(2*BRAKE)+SAFETY_GAP+STOP_MARGIN+PAD+STEP))
        # A 10 cm gap must also be protected laterally over the predicted
        # braking path, not merely at the current footprint. Keep the
        # longitudinal braking margin separate; unknown rear stays unknown.
        self.gap=swept_gap(self.points,k,horizon,follow,lateral_pad=SAFETY_GAP+STEP)
        if self.gap is None:
            self.reason='NO_OBSERVED_CONFLICT_UNKNOWN';self.unknown+=1
            return v,w,state
        gap=max(0.,self.gap-STEP-SAFETY_GAP-STOP_MARGIN)
        self.cap=max(0.,math.sqrt((BRAKE*reaction)**2+2*BRAKE*gap)-BRAKE*reaction)
        cap=min(v,self.cap)
        # A small ramp command at standstill is not an obstacle stop.
        if self.cap<=.05 or (previous_speed>.05 and gap<=previous_speed*reaction+previous_speed**2/(2*BRAKE)):
            self.reason='LIDAR_OBSERVED_STOP';self.stopped+=1
            return 0.,0.,'LIDAR_OBSTACLE_STOP'
        if cap<v-1e-9:
            self.reason='LIDAR_OBSERVED_SLOW';self.slowed+=1
            return cap,cap*k,state
        self.reason='LIDAR_OBSERVED_AHEAD'
        return v,w,state
    def diagnostic(self):
        def encode(x):
            return float(x) if math.isfinite(x) else ('inf' if x==math.inf else '-inf' if x==-math.inf else None)
        return dict(sequence=self.seq,scan_reason=self.scan_reason,reason=self.reason,
                    masked_count=self.masked_count,bad_unmasked=self.bad_count,near_invalid_unmasked=self.near_invalid_count,
                    mask_deg=[[math.degrees(a),math.degrees(b)] for a,b in SIM_MASK],
                    angles_rad=self.angles,raw_ranges=[encode(x) for x in self.raw_ranges] if self.raw_ranges is not None else None,
                    observed_points_m=self.points.tolist(),gap_m=self.gap,cap_mps=self.cap,near_clearance_m=self.near_clearance)
    def evidence(self):
        return dict(lidar_control_enabled=True,lidar_control_mode='OBSERVED_SURFACE_FOLLOW_BRAKE_EXPERIMENTAL',
                    lidar_algorithm_sha='c91f5a8242afaa946e840f20e9a65cb188dd1100',lidar_predicted_lateral_margin_m=SAFETY_GAP+STEP,lidar_scan_updates=self.scan_updates,
                    lidar_slowed_frames=self.slowed,lidar_stopped_frames=self.stopped,
                    lidar_stale_frames=self.stale,lidar_unknown_frames=self.unknown,lidar_near_clearance_stops=self.near_stops,
                    lidar_lane_change_allowed=False,lidar_visibility_verified=False)
