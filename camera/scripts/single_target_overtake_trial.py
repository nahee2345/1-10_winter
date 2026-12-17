"""Experimental single-target Gazebo-only forward lane change.
Uses current camera stripes and C1 returns, never pose/map/traffic truth.
No rear visibility certification. Never enable on hardware or multi-traffic.
"""
import math
import numpy as np
from stage60_camera_control import CAMERA_X,MAX_K,command as camera_command
from c1_follow_guard import swept_gap,MAX_AGE,REACTION,BRAKE,SAFETY_GAP,STOP_MARGIN,PAD,STEP
from c1_core import FRONT_EXTENT,REAR_EXTENT,CAR_WIDTH
from yellow_envelope_control import clearance as yellow_arc_clearance, X_MIN, X_MAX, HALF_WIDTH
from road_side_risk import SideRiskMemory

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

def base_matches(follow,fit):
    """Require current camera-selected path to match the maneuver's target."""
    if follow is None or fit is None:return False
    a=np.asarray(follow,float)
    if a.ndim!=2 or a.shape[1]!=2 or len(a)<6 or not np.isfinite(a).all():return False
    if np.any(np.diff(a[:,0])<-.005):return False
    lo=max(.30,float(a[0,0]));hi=min(.95,float(a[-1,0]))
    if lo>.50 or hi-lo<.30:return False
    x=np.linspace(lo,hi,12);y=np.interp(x,a[:,0],a[:,1])
    return bool(np.max(np.abs(y-fit[0]-fit[1]*x))<=.045)

def safe_base_recovery(v,w,state,follow,yellow,guard,previous_speed):
    """Fresh ordinary camera command; no stale extrapolation or blind steer."""
    if v<=0 or state not in ('TRACKING','RECOVERING_WIDE') or follow is None or yellow is None:return None
    a=np.asarray(follow,float)
    if a.ndim!=2 or a.shape[1]!=2 or len(a)<6 or not np.isfinite(a).all():return None
    if not .15<=a[0,0]<=.50 or abs(a[0,1])>.20 or np.any(np.diff(a[:,0])<-.005):return None
    if a[-1,0]<.65 or a[-1,0]-a[0,0]<.30:return None
    k=w/v
    if not math.isfinite(k) or abs(k)>MAX_K:return None
    speed=min(v,.60)
    horizon=max(.40,previous_speed*.35+previous_speed**2/3.+.15)
    if horizon>1.10:return None
    q=np.linspace(0.,horizon,40)
    arc=np.column_stack((q if abs(k)<1e-8 else np.sin(k*q)/k,
                         np.zeros_like(q) if abs(k)<1e-8 else (1-np.cos(k*q))/k))
    # Verify BOTH boundary sides against the actual selected camera path, not
    # a stale linear fit. Also check the commanded arc and visible obstacles.
    local=np.vstack(([0.,0.],a))
    if not boundaries_visible(yellow,local,2):return None
    if yellow_arc_clearance(yellow,k,horizon,cap=.15,step=.025)<.055:return None
    if path_clearance(guard.points,arc)<.13 or swept_gap(guard.points,k,horizon,a) is not None:return None
    return speed,speed*k,state

def aligned_base_handoff(v,w,state,follow,fit,yellow,guard,previous_speed):
    """Release artificial maneuver crawl only on a currently aligned base guide.
    This is not a rear clearance certificate. Never force acceleration above
    the base camera command; retain the final C1 and yellow gates.
    """
    if state!='TRACKING' or v<=0 or abs(fit[0])>.035 or abs(fit[1])>.075:return None
    if not base_matches(follow,fit) or abs(w/v-tracking_curvature(fit))>.25:return None
    a=np.asarray(follow,float)
    if len(a)<8 or a[0,0]>.50 or a[-1,0]<.90:return None
    if boundary_support(yellow,fit) is None:return None
    # Support the stopping distance with observed camera geometry. Use the
    # prior command as a provisional proxy; no credit for unseen continuation.
    support=min(float(a[-1,0]),1.35)
    cap=max(0.,math.sqrt((1.5*.35)**2+3.*max(0.,support-.15))-1.5*.35)
    speed=min(v,cap)
    s=max(previous_speed,speed)
    horizon=max(.40,s*.35+s*s/3.+.15)
    if speed<=0 or horizon>support:return None
    k=w/v
    boundary=boundary_support(yellow,fit)
    if yellow_arc_clearance(boundary,k,horizon,cap=.15,step=.025)<.055:return None
    if swept_gap(guard.points,k,horizon,a,lateral_pad=.125) is not None:return None
    return speed,speed*k,state

def recover_local_guide(near,wide,last_fit):
    """Reacquire a unique fresh local stripe; reject competing prefixes."""
    if last_fit is None:return None
    ranked=[]
    for p in list(near)+list(wide):
        try:a=np.asarray(p['points_xy_m'],float)+[CAMERA_X,0.]
        except (KeyError,ValueError,TypeError):continue
        if a.ndim!=2 or a.shape[1]!=2 or len(a)<6 or not np.isfinite(a).all():continue
        a=a[np.argsort(a[:,0])]
        a=a[(a[:,0]>=.25)&(a[:,0]<=.95)]
        if len(a)<6 or a[0,0]>.48 or a[-1,0]<.78 or np.ptp(a[:,0])<.30:continue
        k,z=np.polyfit(a[:,0],a[:,1],1)
        if abs(k)>.85 or np.max(np.abs(a[:,1]-z-k*a[:,0]))>.045:continue
        x=np.linspace(max(.35,a[0,0]),min(.78,a[-1,0]),9)
        d=np.abs(z+k*x-last_fit[0]-last_fit[1]*x)
        if d.max()>.095 or abs(k-last_fit[1])>.40:continue
        fit=(float(z),float(k));score=float(d.mean())+.025*abs(k-last_fit[1])
        if any(max(abs(fit[0]+fit[1]*q-f[0]-f[1]*q) for q in (.35,.55,.78))<.035 for _,f,_ in ranked):continue
        ranked.append((score,fit,float(a[-1,0])))
    ranked.sort(key=lambda q:q[0])
    if not ranked or (len(ranked)>1 and ranked[1][0]-ranked[0][0]<.025):return None
    return ranked[0][1],ranked[0][2]

def observed_front_conflict(guard,follow,k):
    """Only currently observed forward points on the selected white guide.
    A side obstacle or absent return is not an overtaking trigger.
    """
    if follow is None or not guard.valid:return None
    a=np.asarray(follow,float);p=np.asarray(guard.points,float)
    if a.ndim!=2 or a.shape[1]!=2 or len(a)<8 or not np.isfinite(a).all() or np.any(np.diff(a[:,0])<-.005) or not len(p):return None
    p=p[(p[:,0]>=max(.30,float(a[0,0])))&(p[:,0]<=min(float(a[-1,0]),4.+FRONT_EXTENT))]
    if not len(p):return None
    y=np.interp(p[:,0],a[:,0],a[:,1])
    p=p[np.abs(p[:,1]-y)<=CAR_WIDTH/2+.045]
    if not len(p):return None
    # Use the same swept-envelope distance as the braking controller.
    return swept_gap(p,k,4.,a)

def adjacent_available(fit,current,yellow,guard):
    """Cheap observed-corridor rejection before creating a transition."""
    d=fit[0]-current[0]
    if not .32<=abs(d)<=.58 or abs(fit[1]-current[1])>.10:return False
    if lane_signature(yellow,fit) is None:return False
    p=guard.points
    if len(p):
        forward=(p[:,0]>=.25)&(p[:,0]<=1.65+FRONT_EXTENT)
        if np.any(forward & (np.abs(p[:,1]-fit[0]-fit[1]*p[:,0])<=CAR_WIDTH/2+.13)):return False
    return True

def transition(offset,slope,horizon=1.65):
    # Observed straight stripe plus cubic lateral blend. No global map.
    length=max(.70,min(1.50,1.50*math.sqrt(abs(offset)/.45)))
    x=np.linspace(0.,horizon,max(2,round(horizon/.025)+1))
    t=np.clip(x/length,0,1);blend=t*t*(3.-2.*t)
    y=(offset+slope*x)*blend
    return np.column_stack((x,y))

def path_clearance(points,path,envelope=None):
    points=np.asarray(points,float)
    if not len(points):return math.inf
    # Signed distance to swept rectangle, including orientation changes.
    h=np.arctan2(np.gradient(path[:,1]),np.gradient(path[:,0]))
    h[0]=0.
    c=np.cos(h)[:,None];s=np.sin(h)[:,None]
    dx=points[None,:,0]-path[:,0,None];dy=points[None,:,1]-path[:,1,None]
    u=c*dx+s*dy;v=-s*dx+c*dy
    lo,hi,half=envelope if envelope is not None else (-REAR_EXTENT,FRONT_EXTENT,CAR_WIDTH/2)
    du=np.maximum(lo-u,u-hi);dv=np.abs(v)-half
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

def tracking_curvature(fit):
    # Lateral offset and heading error, rather than repeatedly pursuing the
    # shallow initial segment of a newly reset cubic transition.
    offset,slope=fit
    look=.95
    y=offset+slope*look
    return float(np.clip(2*y/(look*look+y*y),-.95,.95))

def boundary_support(yellow,fit):
    # Straight boundary lines from currently observed pixels only.
    # Require both boundaries for lane-change entry, with no map extrapolation
    # across a taper or curve. Used to cover the camera's near blind region.
    if yellow is None or len(yellow)<16:return None
    a=np.asarray(yellow,float);x=a[:,0];y=a[:,1]
    a=a[(x>=.30)&(x<=1.40)]
    models=[]
    for sign in (-1,1):
        b=a[sign*(a[:,1]-fit[0]-fit[1]*a[:,0])>.13]
        if len(b)<8 or np.ptp(b[:,0])<.25:return None
        k,z=np.polyfit(b[:,0],b[:,1],1)
        if abs(k-fit[1])>.15 or np.max(np.abs(b[:,1]-k*b[:,0]-z))>.055:return None
        # Extend only a verified straight local line into the near blind area;
        # the current observed endpoint remains the forward limit.
        q=np.linspace(-.15,min(1.40,float(b[:,0].max())),80)
        models.append(np.column_stack((q,z+k*q)))
    return np.vstack(models)

def supported_maneuver_speed(yellow,guard,path,k,previous_speed,requested_speed,*,wide_support=None):
    """Optional multi-target crawl relief, on current raw two-sided support only.

    The lower speed limit remains when an observed stripe or either boundary
    is missing. A fitted boundary is not required for a curved road, but
    both raw boundaries must support the entire candidate braking arc.
    Never treat an unobserved area as clear; final yellow/C1 guards still run.
    """
    crawl=min(requested_speed,.45)
    limit=min(requested_speed,.90)
    if limit<=crawl+1e-9:return crawl,'RAMP'
    if not guard.valid or not math.isfinite(previous_speed) or previous_speed<0 or not math.isfinite(k) or abs(k)>MAX_K:
        return crawl,'INVALID'
    a=np.asarray(yellow,float) if yellow is not None else np.empty((0,2))
    b=np.asarray(path,float) if path is not None else np.empty((0,2))
    if a.ndim!=2 or a.shape[1]!=2 or len(a)<16 or not np.isfinite(a).all() or b.ndim!=2 or b.shape[1]!=2 or len(b)<8 or not np.isfinite(b).all():
        return crawl,'SUPPORT_UNKNOWN'
    # The near guard deliberately crops at +/- .85m. A far outer boundary
    # on a three-stripe road may be outside that crop but still observed in
    # the current wide raster. Add only real pixels; retain every near point.
    if wide_support is not None:
        extra=np.asarray(wide_support(),float)
        if extra.ndim!=2 or extra.shape[1]!=2 or not np.isfinite(extra).all():
            return crawl,'SUPPORT_UNKNOWN'
        if len(extra):a=np.vstack((a,extra))
    support=min(1.10,float(np.linalg.norm(np.diff(b,axis=0),axis=1).sum())-.05)
    # Keep the C1 worst allowed observation age and the same stop allowance.
    # Solve the support-limited cap before ramping, rather than bouncing
    # between .45 and .90 whenever a near-only guide becomes shorter.
    reaction=REACTION+MAX_AGE
    margin=SAFETY_GAP+STOP_MARGIN+PAD+STEP
    if support<.40:return crawl,'HORIZON_UNSUPPORTED'
    cap=max(0.,math.sqrt((BRAKE*reaction)**2+2*BRAKE*max(0.,support-margin))-BRAKE*reaction)
    limit=min(limit,cap)
    if limit<=crawl+1e-9:return crawl,'HORIZON_UNSUPPORTED'
    forward=b[b[:,0]>=.05]
    if len(forward)<2 or forward[0,0]>.50:return crawl,'SUPPORT_UNKNOWN'
    # If the longest candidate lacks coverage, try only lower requested
    # speeds, each with its own full braking horizon and the SAME margins.
    # The previous command still bounds the speed used for every check.
    candidates=[limit]+[q for q in (.75,.60) if crawl+1e-9<q<limit-1e-9]
    for candidate in candidates:
        speed=max(previous_speed,candidate)
        horizon=max(.40,speed*reaction+speed*speed/(2*BRAKE)+margin)
        if horizon>support+1e-9:return crawl,'HORIZON_UNSUPPORTED'
        # Require raw observations on both sides at successive sections
        # including the front extent, not just an isolated distant pixel.
        ss=np.linspace(.35,horizon+FRONT_EXTENT,max(3,int(math.ceil((horizon+FRONT_EXTENT-.35)/.15))+1))
        t=k*ss
        x=ss if abs(k)<1e-8 else np.sin(t)/k
        y=np.zeros_like(ss) if abs(k)<1e-8 else (1-np.cos(t))/k
        dx=a[None,:,0]-x[:,None];dy=a[None,:,1]-y[:,None]
        co=np.cos(t)[:,None];sn=np.sin(t)[:,None]
        u=co*dx+sn*dy;v=-sn*dx+co*dy
        local=np.abs(u)<=.18
        # Only measured wide points can supply a farther road edge.
        # Do not require two edges to be within the original near crop.
        lateral_limit=1.50 if wide_support is not None else .85
        if any(np.any(np.count_nonzero(local&(sign*v>=.15)&(sign*v<=lateral_limit),axis=1)<4) for sign in (-1,1)):
            continue
        if yellow_arc_clearance(a,k,horizon,cap=.15,step=.025)<.055:
            return crawl,'YELLOW_CONFLICT'
        if swept_gap(guard.points,k,horizon,forward,lateral_pad=SAFETY_GAP+STEP) is not None:
            return crawl,'OBSTACLE_CONFLICT'
        return candidate,'SUPPORTED_ARC' if candidate==limit else 'SUPPORTED_SHORTER_ARC'
    return crawl,'TWO_SIDED_SUPPORT_MISSING'

def lane_signature(yellow,fit):
    """Observed distances to BOTH outer boundaries, perpendicular to stripe.
    A local identity cue only; it does not certify rear visibility or topology.
    """
    support=boundary_support(yellow,fit)
    if support is None:return None
    y=support[:,1]-fit[0]-fit[1]*support[:,0]
    scale=math.hypot(1.,fit[1])
    left=y[y>0];right=-y[y<0]
    if not len(left) or not len(right):return None
    d=(float(np.median(right)/scale),float(np.median(left)/scale))
    return d if min(d)>.13 else None

def same_lane_signature(a,b):
    return a is not None and b is not None and max(abs(x-y) for x,y in zip(a,b))<=.085 and abs(sum(a)-sum(b))<=.10

class SingleTargetOvertakeTrial:
    # Only for the scripted 3 km/h single target. Command-based progress is
    # an unverified proxy, NOT rear visibility or measured ego velocity.
    # Lateral maneuver speed is determined by predicted corridor clearance.
    ENTRY_SPEED=1.65
    CHANGE_SPEED=1.65
    TARGET_MAX=1.0
    EGO_FACTOR=.80
    RETURN_FRONT_LIMIT=-REAR_EXTENT-.10-.15
    def __init__(self,target_count=1,*,front_side_guard=False):
        if target_count not in (1,2,3):raise ValueError('invalid scripted target count')
        self.target_count=target_count
        self.side_risk=SideRiskMemory() if front_side_guard else None
        self.phase='FOLLOW';self.last_fit=None;self.path=None;self.last_stamp=None
        self.centered=0;self.started=0;self.changed=0;self.waited=0
        self.reason='FOLLOW';self.commanded_frames=0
        self.side=0;self.spacing=.45;self.front_proxy=None;self.side_scans=0
        self.last_scan=None;self.return_started=0;self.return_completed=0
        self.prepared=0.;self.entry_fit=None;self.slow_entry_frames=0;self.guard_clearance=None
        self.prepare_required=.25
        self.centered_time=0.;self.completion_pending=False;self.completion_checks=0
        self.merge_entries=0;self.merge_follow_frames=0;self.merge_wait_frames=0
        self.merge_clear_time=0.;self.merge_released=0
        self.local_recovered=0;self.base_handoff_frames=0;self.handoff_aborts=0;self.recovery_pending=False;self.recovery_time=0.
        self.recovery_phase=None
        self.early_base_frames=0;self.recovery_follow=None;self.near_abort_frames=0
        self.target_signature=None;self.pending_signature=None;self.recovery_deadline=None
        self.recovered_changes=0;self.recovery_identity_frames=0;self.recovery_identity_expired=0
        self.front_trigger_frames=0;self.candidate_generated=0;self.no_front_frames=0;self.no_adjacent_frames=0
        self.blocked_since=None;self.retry_after=0;self.blocked_aborts=0
        self.candidate_rejection=None;self.candidate_yellow_clearance=None;self.candidate_obstacle_clearance=None
        self.boundary_crawl_frames=0;self.arc_crawl_frames=0;self.crawl_relief_frames=0;self.crawl_relief_reasons={}
    def note_side_sensor_loss(self,stamp):
        if self.side_risk is not None:self.side_risk.invalidate(stamp)
    def pause_for_sensor_loss(self):
        self.note_side_sensor_loss(self.last_stamp or 0)
        # The next command must come from freshly validated ordinary camera
        # control, never a stale transition or an interrupted completion.
        if self.phase not in ('FOLLOW','MERGE_FOLLOW'):
            self.phase='MERGE_FOLLOW';self.merge_entries+=1;self.handoff_aborts+=1
        self.path=None;self.recovery_follow=None;self.last_fit=None
        self.front_proxy=None;self.side_scans=0;self.last_scan=None
        self.pending_signature=None;self.target_signature=None;self.recovery_deadline=None
        self.centered_time=0.;self.completion_pending=False;self.recovery_pending=False
        self.recovery_time=0.;self.merge_clear_time=0.;self.prepared=0.;self.blocked_since=None
        self.retry_after=max(self.retry_after,(self.last_stamp or 0)+1_000_000_000)
        self.reason='SUPERVISOR_SENSOR_PAUSE'
    def wait(self,reason):
        self.centered_time=0.;self.waited+=1;self.reason=reason
        return 0.,0.,'OVERTAKE_WAIT'
    def safe(self,path,yellow,guard,required=2):
        self.candidate_rejection=None
        self.candidate_yellow_clearance=None;self.candidate_obstacle_clearance=None
        if not boundaries_visible(yellow,path,required):
            self.candidate_rejection='BOUNDARY_SUPPORT';return False
        self.candidate_yellow_clearance=path_clearance(yellow,path,(X_MIN,X_MAX,HALF_WIDTH))
        if self.candidate_yellow_clearance<.035:
            self.candidate_rejection='YELLOW_CLEARANCE';return False
        self.candidate_obstacle_clearance=path_clearance(guard.points,path)
        if self.candidate_obstacle_clearance<.13:
            self.candidate_rejection='OBSTACLE_CLEARANCE';return False
        return True
    def abort_or_wait(self,v,w,state,follow,yellow,guard,previous_speed,near,dt,reason):
        """Recover safely or release a persistently blocked override at rest.
        All subsequent base commands still pass the external yellow/C1 gates.
        """
        self.path=None;self.completion_pending=False
        if self.blocked_since is None:self.blocked_since=self.last_stamp
        recovery=safe_base_recovery(v,w,state,follow,yellow,guard,previous_speed)
        if recovery is not None:
            self.handoff_aborts+=1;self.blocked_aborts+=int(reason!='TARGET_GUIDE_LOST')
            self.retry_after=self.last_stamp+1_000_000_000
            self.blocked_since=None
            return self.merge_follow(*recovery,follow,yellow,guard,'MANEUVER_ABORT_BASE_TRACKING')
        pool=[]
        for p in near:
            try:
                a=np.asarray(p['points_xy_m'],float)+[CAMERA_X,0.]
                if a.ndim==2 and a.shape[1]==2 and len(a)>=6 and np.isfinite(a).all() and abs(a[0,1])<=.16 and float(p.get('length_m',0.))>=.30:
                    pool.append((p,a))
            except (KeyError,ValueError,TypeError):continue
        if len(pool)==1:
            p,a=pool[0]
            nv,nw,ns=camera_command([p],min(.40,max(.05,previous_speed+.8*dt)))
            recovery=safe_base_recovery(nv,nw,ns,a,yellow,guard,previous_speed)
            if recovery is not None:
                self.handoff_aborts+=1;self.near_abort_frames+=1;self.blocked_aborts+=int(reason!='TARGET_GUIDE_LOST')
                self.retry_after=self.last_stamp+1_000_000_000;self.blocked_since=None
                self.recovery_follow=a
                return self.merge_follow(*recovery,a,yellow,guard,'MANEUVER_ABORT_NEAR_TRACKING')
        if previous_speed<=.05 and self.last_stamp-self.blocked_since>=350_000_000:
            # Release the stale maneuver at zero command. Never drive on the
            # rejected candidate. A fresh base path and final guards are needed.
            self.handoff_aborts+=1;self.blocked_aborts+=int(reason!='TARGET_GUIDE_LOST')
            self.retry_after=self.last_stamp+1_000_000_000;self.blocked_since=None
            self.merge_follow(0.,0.,'OVERTAKE_WAIT',follow,yellow,guard,'MANEUVER_ABORT_BLOCKED_STOP')
            return 0.,0.,'OVERTAKE_WAIT'
        return self.wait(reason)
    def merge_follow(self,v,w,state,follow,yellow,guard,reason):
        # Merge is a passive rearm/identity state, not a steering controller.
        # Entry from an unfinished maneuver requires guarded recovery or zero command.
        if self.phase!='MERGE_FOLLOW':
            # Preserve a bounded chance to independently re-identify the
            # target after aborting its steering. Never count the abort itself.
            self.pending_signature=self.target_signature if self.phase=='CHANGING' and reason.startswith('MANEUVER_ABORT') else None
            self.recovery_deadline=self.last_stamp+2_500_000_000 if self.pending_signature is not None else None
            self.recovery_time=0.
            self.phase='MERGE_FOLLOW';self.merge_entries+=1;self.merge_clear_time=0.
        self.path=None;self.front_proxy=None;self.side_scans=0
        self.centered_time=0.;self.completion_pending=False
        self.reason=reason
        # The ordinary branch controller has already qualified its own
        # current near/wide/curved path, and the yellow guard has run. Do not
        # reapply straight-maneuver geometry gates here: doing so caused a
        # stop/ramp oscillation on single-lane bends after a successful pass.
        # Preserve all base stops, including missing vision, and let the
        # caller apply the same final C1 gate as ordinary FOLLOW.
        if v<=0 or state not in ('TRACKING','RECOVERING_WIDE'):
            self.merge_wait_frames+=1
            return v,w,state
        a=np.asarray(follow,float) if follow is not None else np.empty((0,2))
        if (a.ndim!=2 or a.shape[1]!=2 or len(a)<2 or not np.isfinite(a).all()
            or yellow is None or len(yellow)<8):
            self.merge_wait_frames+=1
            return self.wait('MERGE_WAIT_CURRENT_CAMERA_PATH')
        self.merge_follow_frames+=1
        return v,w,state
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
    def update(self,v,w,state,*,stamp,wide,follow,yellow,guard,age,delta,previous_speed,near=(),wide_yellow_support=None):
        raw_dt=.03 if self.last_stamp is None else (stamp-self.last_stamp)/1e9
        dt=max(0.,min(.10,raw_dt))
        self.last_stamp=stamp;self.path=None;self.completion_pending=False;self.recovery_pending=False;self.recovery_follow=None
        healthy=guard.valid and 0<=age<=MAX_AGE and -.10<=delta<=MAX_AGE
        if not healthy:
            if self.phase!='FOLLOW':
                self.prepared=0.;self.front_proxy=None;self.side_scans=0
                self.pending_signature=None;self.recovery_time=0.;self.merge_clear_time=0.
                return self.wait('STALE_SCAN')
            return v,w,state
        if self.side_risk is not None and self.phase in ('FOLLOW','PREPARE') and self.side_risk.last_seq!=guard.seq:
            current=straight_fit(follow) if follow is not None and state=='TRACKING' else None
            self.side_risk.observe(guard.seq,stamp,guard.points,yellow,current)
        if raw_dt>.15 or raw_dt<0:
            self.centered_time=0.;self.prepared=0.;self.front_proxy=None;self.side_scans=0
            self.pending_signature=None;self.recovery_time=0.;self.merge_clear_time=0.
        if self.front_proxy is not None and self.phase in ('PASSING','RETURNING'):
            # Count closing motion even when the current guide is temporarily lost.
            # No forward credit after a missed frame or during a stopped command.
            self.front_proxy+=(self.TARGET_MAX-self.EGO_FACTOR*max(0.,previous_speed))*dt
        if self.phase=='RETURN_COMPLETE':self.phase='FOLLOW'
        # Ordinary driving does not fit adjacent stripes or generate an
        # overtaking path until the current forward corridor is obstructed.
        if self.phase in ('FOLLOW','PREPARE'):
            if stamp<self.retry_after:
                self.phase='FOLLOW';self.reason='FOLLOW_ABORT_COOLDOWN';return v,w,state
            current=straight_fit(follow) if follow is not None else None
            eligible=state=='TRACKING' and v>0 and current is not None and abs(current[0])<=.10 and abs(current[1])<=.15 and abs(w/v)<=.35
            gap=observed_front_conflict(guard,follow,w/v) if eligible else None
            if gap is None or not .85<=gap<=4.:
                self.phase='FOLLOW';self.prepared=0.;self.no_front_frames+=1
                self.reason='FOLLOW' if eligible else 'FOLLOW_NO_STABLE_CURRENT_GUIDE'
                return v,w,state
        fits=guides(wide)
        # After alignment, ordinary camera steering owns the vehicle. The
        # overtaking state only observes the other lane and may request return.
        if self.phase=='PASSING':
            current=straight_fit(follow) if follow is not None else None
            if current is None or not base_matches(follow,current) or v<=0 or state not in ('TRACKING','RECOVERING_WIDE'):
                return self.merge_follow(v,w,state,follow,yellow,guard,'MERGE_FOLLOW_BASE_PATH')
            distinct=any(.32<=-self.side*(q[0]-current[0])<=.58 and abs(q[1]-current[1])<.12 for q in fits)
            if not distinct or abs(current[0])>.10 or abs(current[1])>.15:
                return self.merge_follow(v,w,state,follow,yellow,guard,'MERGE_FOLLOW_NO_PARALLEL_LANE')
            self.last_fit=current
            if self.target_count>1:
                # No single-target command-distance proxy with ambiguous object identity.
                # Only monitor ordinary tracking, never request a blind return.
                self.front_proxy=None;self.side_scans=0
                self.reason='MULTI_PASSING_BASE_TRACKING';self.base_handoff_frames+=1
                self.phase='FOLLOW';self.retry_after=stamp+500_000_000
                return v,w,state
            self.progress(current,guard,dt,previous_speed)
            if self.side_scans>=2 and self.front_proxy is not None and self.front_proxy<=self.RETURN_FRONT_LIMIT:
                returns=[]
                for q in fits:
                    d=q[0]-current[0]
                    if .32<=-self.side*d<=.58 and abs(q[1]-current[1])<=.10:
                        plan=transition(*q)
                        if self.safe(plan,yellow,guard):returns.append((abs(abs(d)-self.spacing),q,plan))
                if returns:
                    returns.sort(key=lambda z:z[0]);_,self.last_fit,self.path=returns[0]
                    self.phase='RETURNING';self.return_started+=1;self.centered_time=0.
                else:
                    self.reason='PASSING_BASE_TRACKING';self.base_handoff_frames+=1;return v,w,state
            else:
                self.reason='PASSING_BASE_TRACKING';self.base_handoff_frames+=1;return v,w,state
        if self.phase=='MERGE_FOLLOW':
            # Rearm only after two distinct, parallel observed stripes persist.
            current=straight_fit(follow) if follow is not None else None
            distinct=current is not None and any(.32<=abs(q[0]-current[0])<=.58 and abs(q[1]-current[1])<=.10 for q in fits)
            ready=bool(distinct and v>0 and state=='TRACKING' and abs(current[0])<.10 and abs(current[1])<.15 and boundary_support(yellow,current) is not None)
            # Keep ordinary steering throughout recovery. Re-identify the
            # target only on the same observed-width road, with the original
            # stripe still visible on its expected side and accepted motion.
            if self.pending_signature is not None:
                if stamp>self.recovery_deadline:
                    self.pending_signature=None;self.recovery_time=0.;self.recovery_identity_expired+=1
                else:
                    sig=lane_signature(yellow,current) if current is not None else None
                    other=any(.32<=-self.side*(q[0]-current[0])<=.58 and abs(q[1]-current[1])<=.10 for q in fits) if current is not None else False
                    if sig is not None and abs(sum(sig)-sum(self.pending_signature))>.10:
                        # An observed narrowing/expansion invalidates identity.
                        self.pending_signature=None;self.recovery_time=0.;self.recovery_identity_expired+=1
                    elif ready and other and same_lane_signature(sig,self.pending_signature) and abs(current[0])<=.035 and abs(current[1])<=.075 and base_matches(follow,current):
                        result=self.merge_follow(v,w,state,follow,yellow,guard,'RECOVERY_TARGET_ALIGNMENT')
                        self.recovery_pending=result[0]>0
                        self.last_fit=current
                        return result
                    else:
                        self.recovery_time=0.
                        return self.merge_follow(v,w,state,follow,yellow,guard,'RECOVERY_BASE_TRACKING')
            self.merge_clear_time=self.merge_clear_time+dt if ready else 0.
            if self.merge_clear_time<.50 or stamp<self.retry_after:
                return self.merge_follow(v,w,state,follow,yellow,guard,'MERGE_FOLLOW_REARM_WAIT')
            self.phase='FOLLOW';self.merge_released+=1;self.prepared=0.;self.last_fit=None
        if self.phase in ('FOLLOW','PREPARE'):
            preparing=self.phase=='PREPARE'
            self.reason='FOLLOW' if not preparing else 'PREPARE_DECEL'
            if follow is None or v<=0:
                if preparing:return self.wait('PREPARE_CURRENT_GUIDE_LOST')
                return v,w,state
            current=straight_fit(follow)
            if current is None or abs(current[0])>.10 or abs(current[1])>.15 or abs(w/v)>.35:
                if preparing:return self.wait('PREPARE_CURRENT_GUIDE_UNCERTAIN')
                return v,w,state
            gap=observed_front_conflict(guard,follow,w/v)
            if gap is None or not .85<=gap<=4.:
                self.phase='FOLLOW';self.prepared=0
                return v,w,state
            self.front_trigger_frames+=1
            options=[];side_veto=None
            for fit in fits:
                d=fit[0]-current[0]
                if not adjacent_available(fit,current,yellow,guard):continue
                if self.side_risk is not None and self.side_risk.blocked(d,stamp):
                    side_veto=self.side_risk.reason;continue
                path=transition(*fit)
                if self.safe(path,yellow,guard):
                    options.append((abs(abs(d)-.45),fit,path,d))
            if not options:
                self.phase='FOLLOW';self.prepared=0
                self.no_adjacent_frames+=1
                self.reason=side_veto or 'NO_OBSERVED_SAFE_ADJACENT_GUIDE';return v,w,state
            options.sort(key=lambda item:item[0])
            _,fit,plan,d=options[0]
            if previous_speed>self.ENTRY_SPEED or preparing:
                if not preparing:
                    self.prepared=0.;self.entry_fit=fit
                    self.prepare_required=max(.25,(previous_speed-self.ENTRY_SPEED)/1.5+.25)
                self.phase='PREPARE';self.slow_entry_frames+=1
                self.prepared=self.prepared+dt if previous_speed<=self.ENTRY_SPEED else 0.
                if self.prepared<self.prepare_required:
                    cap=min(v,self.ENTRY_SPEED);return cap,cap*w/v,state
            self.candidate_generated+=1
            if self.side_risk is not None:self.side_risk.active_seq=None
            self.last_fit=fit;self.path=plan
            self.target_signature=lane_signature(yellow,fit);self.pending_signature=None
            self.side=1 if d>0 else -1;self.spacing=abs(d)
            self.phase='CHANGING';self.started+=1;self.centered=0;self.centered_time=0.;self.blocked_since=None
            self.front_proxy=None;self.side_scans=0;self.last_scan=None
        elif self.path is None:
            # Prefer the same wide stripe; if the long fit disappears, use
            # fresh near support, never switch to an unrelated adjacent stripe.
            def matching(pool):
                return sorted((q for q in pool if abs(q[0]-self.last_fit[0])<=.14 and abs(q[1]-self.last_fit[1])<=.25),
                              key=lambda q:abs(q[0]-self.last_fit[0])+.3*abs(q[1]-self.last_fit[1]))
            options=matching(fits);short=False
            if not options:
                options=matching(guides(list(wide)+list(near),.90));short=True
            local=None
            if not options:
                local=recover_local_guide(near,wide,self.last_fit)
                if local is not None:
                    options=[local[0]];short=True;self.local_recovered+=1
            if not options:
                return self.abort_or_wait(v,w,state,follow,yellow,guard,previous_speed,near,dt,'TARGET_GUIDE_LOST')
            fit=options[0]
            if self.side_risk is not None and self.phase=='CHANGING' and self.side_risk.current_target_conflict(guard.points,yellow,fit,guard.seq):
                return self.abort_or_wait(v,w,state,follow,yellow,guard,previous_speed,near,dt,'TARGET_SIDE_OBSERVED_OR_UNKNOWN_RISK')
            path=transition(*fit,horizon=local[1] if local is not None else .90 if short else 1.65)
            if not self.safe(path,yellow,guard,required=1):
                if self.phase=='PASSING':
                    return self.merge_follow(v,w,state,follow,yellow,guard,'MERGE_FOLLOW_CURVED_OR_BLOCKED')
                reason='CANDIDATE_'+str(self.candidate_rejection or 'CLEARANCE_UNKNOWN_OR_BLOCKED')
                return self.abort_or_wait(v,w,state,follow,yellow,guard,previous_speed,near,dt,reason)
            self.last_fit=fit;self.path=path
            if self.phase=='PASSING':
                distinct=any(.32<=-self.side*(q[0]-fit[0])<=.58 and abs(q[1]-fit[1])<.12 for q in fits)
                if not distinct or short or abs(fit[1])>.25:
                    return self.merge_follow(v,w,state,follow,yellow,guard,'MERGE_FOLLOW_NO_PARALLEL_LANE')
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
                        self.phase='RETURNING';self.return_started+=1;self.centered=0;self.centered_time=0.
            elif self.phase=='RETURNING':
                if self.front_proxy is None:return self.wait('RETURN_PROGRESS_UNKNOWN')
                if self.front_proxy> -REAR_EXTENT-.10:
                    return self.wait('RETURN_REAR_MARGIN_PROXY_LOST')
        if self.phase in ('CHANGING','RETURNING'):
            # Require the observed target AND the other stripe at its expected
            # side, preventing an accidental handoff to the old stripe.
            other_side=-self.side if self.phase=='CHANGING' else self.side
            distinct=any(.32<=other_side*(q[0]-self.last_fit[0])<=.58 and
                         abs(q[1]-self.last_fit[1])<.12 for q in fits)
            aligned=abs(self.last_fit[0])<=.035 and abs(self.last_fit[1])<=.075
            agreement=state=='TRACKING' and v>0 and base_matches(follow,self.last_fit) and abs(w/v-tracking_curvature(self.last_fit))<=.25
            self.completion_pending=bool(aligned and distinct and agreement)
            # The multi-target experiment must not crawl at a fixed .60 m/s
            # once the target and the base guide already agree. Confirmation
            # is still accumulated only after accepted final guarded commands.
            if self.target_count>1 and self.phase=='CHANGING' and aligned and agreement:
                handoff=aligned_base_handoff(v,w,state,follow,self.last_fit,yellow,guard,previous_speed)
                if handoff is not None:
                    self.path=None;self.early_base_frames+=1
                    self.reason='ALIGNED_BASE_SPEED_HANDOFF'
                    return handoff
            # Transfer steering before the strict completion gate, once the
            # ordinary selected path and the target are physically close.
            # Continue checking completion separately on accepted commands.
            if distinct and state=='TRACKING' and v>0 and abs(self.last_fit[0])<=.16 and abs(self.last_fit[1])<=.35 and base_matches(follow,self.last_fit):
                recovery=safe_base_recovery(v,w,state,follow,yellow,guard,previous_speed)
                if recovery is not None:
                    self.path=None;self.early_base_frames+=1
                    self.reason='ALIGN_BASE_TRACKING'
                    return recovery
        self.reason='TRIAL_'+self.phase
        k=tracking_curvature(self.last_fit)
        limit=max(self.CHANGE_SPEED,min(3.0556,v if v>0 else previous_speed)) if self.phase=='PASSING' else self.CHANGE_SPEED
        if self.phase=='PASSING' and abs(self.last_fit[0])>.08:limit=min(limit,self.CHANGE_SPEED)
        if self.path[-1,0]<1.0:limit=min(limit,.60)
        speed=min(limit,max(0.,previous_speed)+.8*dt)
        if speed<=0:return self.wait('WAIT_SPEED_RAMP')
        # Check actual commanded arc against the conservative yellow envelope,
        # including estimated braking distance. Do not blindly trust the display path.
        horizon=min(1.35,max(.35,previous_speed*.35+previous_speed**2/3.+.15))
        boundary=boundary_support(yellow,self.last_fit)
        raw_boundary=boundary is None
        if raw_boundary:
            boundary=yellow
            self.boundary_crawl_frames+=1
        if boundary is None or len(boundary)<8:
            return self.abort_or_wait(v,w,state,follow,yellow,guard,previous_speed,near,dt,'YELLOW_SUPPORT_LOST')
        self.guard_clearance=yellow_arc_clearance(boundary,k,horizon,cap=.15,step=.025)
        if self.guard_clearance<.055:
            # Only accept alternatives with independently checked obstacle clearance.
            alternatives=[]
            for q in (k*.75,k*.5,0.,-.25,.25):
                d=yellow_arc_clearance(boundary,q,horizon,cap=.15,step=.025)
                if d>=.055 and swept_gap(guard.points,q,horizon) is None:
                    alternatives.append((abs(q-k),q,d))
            if not alternatives:
                if self.phase=='PASSING':
                    return self.merge_follow(v,w,state,follow,yellow,guard,'MERGE_FOLLOW_BOUNDARY_RISK')
                return self.abort_or_wait(v,w,state,follow,yellow,guard,previous_speed,near,dt,'PREDICTED_YELLOW_UNSAFE')
            _,k,self.guard_clearance=min(alternatives)
            self.arc_crawl_frames+=1
            raw_boundary=True
        # A failed straight-boundary fit need not imply that BOTH current
        # raw boundaries are missing (for example, at a curved merge).
        # Preserve the old .45 m/s fallback unless the full new arc passes
        # independent two-sided observation, clearance and braking checks.
        if raw_boundary:
            if self.target_count>1 and self.side_risk is not None and self.phase=='CHANGING':
                speed,reason=supported_maneuver_speed(yellow,guard,self.path,k,previous_speed,speed,wide_support=wide_yellow_support)
                self.crawl_relief_reasons[reason]=self.crawl_relief_reasons.get(reason,0)+1
                self.crawl_relief_frames+=int(speed>.45+1e-9)
            else:
                speed=min(speed,.45)
        self.blocked_since=None;self.commanded_frames+=1
        return speed,speed*k,'TRACKING'
    def confirm_command(self,accepted,speed,state,dt):
        # Count only successfully issued moving commands, after both guards.
        if self.phase=='MERGE_FOLLOW' and self.pending_signature is not None:
            valid=accepted and speed>.15 and state=='TRACKING' and self.recovery_pending
            self.recovery_time=self.recovery_time+min(.10,max(0.,dt)) if valid else 0.
            if valid:self.recovery_identity_frames+=1
            if self.recovery_time>=.35:
                self.phase='PASSING';self.changed+=1;self.recovered_changes+=1
                self.pending_signature=None;self.recovery_time=0.
                self.reason='RECOVERED_TARGET_BASE_TRACKING'
            return
        if self.phase not in ('CHANGING','RETURNING'):return
        valid=accepted and speed>.15 and state=='TRACKING' and self.completion_pending
        self.centered_time=self.centered_time+min(.10,max(0.,dt)) if valid else 0.
        if valid:self.completion_checks+=1
        if self.centered_time>=.35:
            if self.phase=='CHANGING':self.phase='PASSING';self.changed+=1
            else:self.phase='RETURN_COMPLETE';self.return_completed+=1
            self.reason='TRIAL_'+self.phase;self.centered_time=0.
    def evidence(self):
        return dict(lidar_lane_change_allowed=bool(self.started),
            lidar_lane_change_scope='SINGLE_TARGET_GAZEBO_ONLY_NO_REAR_CERTIFICATION' if self.target_count==1 else 'MULTI_TARGET_GAZEBO_FORWARD_ONLY_NO_REAR_CERTIFICATION',
            scripted_target_count=self.target_count,
            experimental_overtake_started=self.started,experimental_lane_change_completed=self.changed,
            experimental_overtake_commanded_frames=self.commanded_frames,
            experimental_overtake_wait_frames=self.waited,experimental_overtake_phase=self.phase,
            experimental_overtake_reason=self.reason,experimental_slow_entry_frames=self.slow_entry_frames,experimental_completion_checks=self.completion_checks,experimental_return_started=self.return_started,
            experimental_return_completed=self.return_completed,
            experimental_front_trigger_frames=self.front_trigger_frames,experimental_overtake_paths_activated=self.candidate_generated,
            experimental_no_front_frames=self.no_front_frames,experimental_no_adjacent_frames=self.no_adjacent_frames,
            experimental_recovered_lane_changes=self.recovered_changes,experimental_recovery_identity_frames=self.recovery_identity_frames,
            experimental_recovery_identity_expired=self.recovery_identity_expired,experimental_base_handoff_frames=self.base_handoff_frames,experimental_early_base_frames=self.early_base_frames,experimental_near_abort_frames=self.near_abort_frames,experimental_local_guide_recovered=self.local_recovered,
            experimental_blocked_aborts=self.blocked_aborts,experimental_maneuver_aborts=self.handoff_aborts,experimental_merge_entries=self.merge_entries,experimental_merge_follow_frames=self.merge_follow_frames,
            experimental_merge_wait_frames=self.merge_wait_frames,experimental_merge_rearmed=self.merge_released,
            experimental_boundary_crawl_frames=self.boundary_crawl_frames,experimental_arc_crawl_frames=self.arc_crawl_frames,
            experimental_crawl_relief_frames=self.crawl_relief_frames,experimental_crawl_relief_reasons=self.crawl_relief_reasons,
            return_progress_source='SIDE_SCAN_AND_UNVERIFIED_COMMAND_PROXY' if self.target_count==1 else 'DISABLED_MULTI_TARGET',
            return_allowed=False,front_side_guard_profile=self.side_risk is not None,
            **(self.side_risk.evidence() if self.side_risk is not None else {}))
