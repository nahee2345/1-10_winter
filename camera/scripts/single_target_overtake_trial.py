"""Experimental single-target Gazebo-only forward lane change.
Uses current camera stripes and C1 returns, never pose/map/traffic truth.
No rear visibility certification. Never enable on hardware or multi-traffic.
"""
import math
import numpy as np
from stage60_camera_control import CAMERA_X,MAX_K,command as camera_command
from c1_follow_guard import swept_gap,MAX_AGE,SAFETY_GAP,CREEP_AGE,creep_limit,creep_stop_travel
from c1_core import FRONT_EXTENT,REAR_EXTENT,CAR_WIDTH
from yellow_envelope_control import clearance as yellow_arc_clearance, X_MIN, X_MAX, HALF_WIDTH

def straight_fit(a,min_end=1.70,*,max_end=2.35):
    a=np.asarray(a,dtype=float)
    if a.ndim!=2 or a.shape[1]!=2 or len(a)<8 or not np.isfinite(a).all():return None
    a=a[np.argsort(a[:,0])]
    a=a[(a[:,0]>=.25)&(a[:,0]<=max_end)]
    if len(a)<8 or a[0,0]>.65 or a[-1,0]<min_end or np.ptp(a[:,0])<min(1.10,min_end-.45):return None
    k,y=np.polyfit(a[:,0],a[:,1],1)
    if abs(k)>.65 or np.max(np.abs(a[:,1]-(y+k*a[:,0])))>.045:return None
    return float(y),float(k)

def entry_curvature_allowed(follow,k):
    """Allow mild bends only when the observed guide still supports the
    existing local straight-transition model. Keep sharp bends excluded."""
    if not math.isfinite(k) or abs(k)>.55:return False
    if abs(k)<=.35:return True
    if follow is None or straight_fit(follow) is None:return False
    a=np.asarray(follow,float)
    a=a[(a[:,0]>=.25)&(a[:,0]<=1.70)]
    if len(a)<8 or np.ptp(a[:,0])<1.0:return False
    x=a[:,0];y=a[:,1]
    c,b,_=np.polyfit(x,y,2)
    curvature=np.max(np.abs(2*c)/(1+(2*c*x+b)**2)**1.5)
    return bool(np.isfinite(curvature) and curvature<=.35)

def guides(wide,min_end=1.70):
    result=[]
    for p in wide:
        try:fit=straight_fit(np.asarray(p['points_xy_m'],float)+[CAMERA_X,0.],min_end)
        except (KeyError,ValueError,TypeError):continue
        if fit is None:continue
        if not any(abs(fit[0]-q[0])<.035 and abs(fit[1]-q[1])<.06 for q in result):
            result.append(fit)
    return result

def confirmed_target(fit,wide,near):
    """Require continuous wide support and independent near agreement."""
    for pool,end in ((wide,2.10),(near,.90)):
        found=False
        for path in pool:
            try:a=np.asarray(path['points_xy_m'],float)+[CAMERA_X,0.]
            except (KeyError,ValueError,TypeError):continue
            q=straight_fit(a,min_end=end)
            if q is None or abs(q[0]-fit[0])>.035 or abs(q[1]-fit[1])>.06:continue
            if not base_matches(a,fit):continue
            x=a[(a[:,0]>=.25)&(a[:,0]<=2.35),0]
            if np.max(np.diff(x))>.15:continue
            found=True
            break
        if not found:return False
    return True

def corroborated_entry_prefix(a,near):
    """Only for a fully observed transition prefix, not a blind short guide.

    The ordinary candidate rear-axle horizon is 1.65 m, plus the forward
    corner radius of the vehicle footprint. A bend AFTER that envelope need not invalidate entry.
    Retain the same fit residual and confirm the prefix independently
    in the current near scale. No extension through an occlusion.
    """
    if straight_fit(a) is not None:return None
    fit=straight_fit(a,min_end=1.65+math.hypot(FRONT_EXTENT,CAR_WIDTH/2),max_end=2.08)
    if fit is None:return None
    matches=[]
    for p in near:
        try:b=np.asarray(p['points_xy_m'],float)+[CAMERA_X,0.]
        except (KeyError,ValueError,TypeError):continue
        q=straight_fit(b,min_end=.90)
        if q is None or abs(q[0]-fit[0])>.035 or abs(q[1]-fit[1])>.10:continue
        if not base_matches(b,fit):continue
        if not any(abs(q[0]-old[0])<.035 and abs(q[1]-old[1])<.06 for old in matches):matches.append(q)
    return fit if len(matches)==1 else None

def local_entry_guides(wide,near,normal):
    extra=[]
    for p in wide:
        try:a=np.asarray(p['points_xy_m'],float)+[CAMERA_X,0.]
        except (KeyError,ValueError,TypeError):continue
        fit=corroborated_entry_prefix(a,near)
        if fit is None:continue
        if not any(abs(fit[0]-q[0])<.035 and abs(fit[1]-q[1])<.06 for q in normal+extra):
            extra.append(fit)
    return extra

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

def adjacent_rejection(fit,current,yellow,guard,*,detail=None):
    """Existing forward-only candidate gates, with explicit rejection causes."""
    d=fit[0]-current[0]
    if not .32<=abs(d)<=.58 or abs(fit[1]-current[1])>.10:return 'PARALLEL_GUIDE_GEOMETRY'
    if lane_signature(yellow,fit,detail=detail) is None:return 'BOUNDARY_SUPPORT'
    p=guard.points
    if len(p):
        forward=(p[:,0]>=.25)&(p[:,0]<=1.65+FRONT_EXTENT)
        if np.any(forward & (np.abs(p[:,1]-fit[0]-fit[1]*p[:,0])<=CAR_WIDTH/2+.13)):
            return 'OBSERVED_ADJACENT_OBSTACLE'
    return None

def adjacent_available(fit,current,yellow,guard):
    return adjacent_rejection(fit,current,yellow,guard) is None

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

def creep_curvature(fit,limit):
    # Keep the lead in the tracking corridor while accelerating. Use the
    # same steering geometry for the motion forecast and issued command.
    k=tracking_curvature(fit)
    return math.copysign(min(abs(k),.035/limit),k)

def boundary_support(yellow,fit,*,detail=None):
    # Straight boundary lines from currently observed pixels only.
    # Require both boundaries for lane-change entry, with no map extrapolation
    # across a taper or curve. Used to cover the camera's near blind region.
    if yellow is None or len(yellow)<16:
        if detail is not None:detail.append('INSUFFICIENT_TOTAL_POINTS')
        return None
    a=np.asarray(yellow,float);x=a[:,0];y=a[:,1]
    a=a[(x>=.30)&(x<=1.40)]
    models=[]
    for sign in (-1,1):
        b=a[sign*(a[:,1]-fit[0]-fit[1]*a[:,0])>.13]
        if len(b)<8 or np.ptp(b[:,0])<.25:
            if detail is not None:detail.append(f'SIDE_{sign}_INSUFFICIENT_POINTS_OR_SPAN')
            return None
        k,z=np.polyfit(b[:,0],b[:,1],1)
        if abs(k-fit[1])>.15:
            if detail is not None:detail.append(f'SIDE_{sign}_SLOPE_MISMATCH')
            return None
        if np.max(np.abs(b[:,1]-k*b[:,0]-z))>.055:
            if detail is not None:detail.append(f'SIDE_{sign}_FIT_RESIDUAL')
            return None
        # Extend only a verified straight local line into the near blind area;
        # the current observed endpoint remains the forward limit.
        q=np.linspace(-.15,min(1.40,float(b[:,0].max())),80)
        models.append(np.column_stack((q,z+k*q)))
    return np.vstack(models)

def lane_signature(yellow,fit,*,detail=None):
    """Observed distances to BOTH outer boundaries, perpendicular to stripe.
    A local identity cue only; it does not certify rear visibility or topology.
    """
    support=boundary_support(yellow,fit,detail=detail)
    if support is None:return None
    y=support[:,1]-fit[0]-fit[1]*support[:,0]
    scale=math.hypot(1.,fit[1])
    left=y[y>0];right=-y[y<0]
    if not len(left) or not len(right):return None
    d=(float(np.median(right)/scale),float(np.median(left)/scale))
    if min(d)<=.13 and detail is not None:detail.append('BOUNDARY_OFFSET_TOO_CLOSE')
    return d if min(d)>.13 else None

def same_lane_signature(a,b):
    return a is not None and b is not None and max(abs(x-y) for x,y in zip(a,b))<=.085 and abs(sum(a)-sum(b))<=.10

def shadow_prefix_candidate(wide,near,fits,current,yellow,guard,gap,*,minimum=.85):
    """Diagnostic only. Forward geometry is not rear clearance or permission to move."""
    if gap is None or gap<minimum:return 'FRONT_GAP_TOO_SHORT'
    extra=local_entry_guides(wide,near,fits)
    if not extra:return 'NO_CORROBORATED_PREFIX'
    rejections=set()
    for fit in extra:
        rejection=adjacent_rejection(fit,current,yellow,guard)
        if rejection is None:
            plan=transition(*fit)
            if not boundaries_visible(yellow,plan,2):rejection='TRANSITION_BOUNDARY_SUPPORT'
            elif path_clearance(yellow,plan,(X_MIN,X_MAX,HALF_WIDTH))<.035:rejection='TRANSITION_YELLOW_CLEARANCE'
            elif path_clearance(guard.points,plan)<.13:rejection='TRANSITION_OBSTACLE_CLEARANCE'
            else:return 'FORWARD_GEOMETRY_ONLY_REAR_UNKNOWN'
        rejections.add(rejection)
    return '|'.join(sorted(rejections))

class SingleTargetOvertakeTrial:
    # Only for the scripted 3 km/h single target. Command-based progress is
    # an unverified proxy, NOT rear visibility or measured ego velocity.
    # Lateral maneuver speed is determined by predicted corridor clearance.
    ENTRY_SPEED=1.65
    CHANGE_SPEED=1.65
    # Legacy fleet trials only. Predictive entry checks the actual maneuver.
    FLEET_ENTRY_GAP=.85
    STALL_WAIT_NS=5_000_000_000
    STALL_FRONT_MAX=1.65
    GAP_OPEN_SPEED=.10
    GAP_OPEN_DECEL=.80
    GAP_OPEN_LIMIT_NS=3_000_000_000
    TARGET_MAX=1.0
    EGO_FACTOR=.80
    RETURN_FRONT_LIMIT=-REAR_EXTENT-.10-.15
    def __init__(self,target_count=1,*,shadow_prefix=False,early_pass=False):
        if target_count not in (1,2,3,10):raise ValueError('invalid scripted target count')
        if early_pass and target_count!=10:raise ValueError('early pass requires ten simulated targets')
        self.predictor=None
        self.creep_seq=None
        self.creep_id=None
        self.pending_entry=None
        self.early_pass=early_pass
        self.early_gap_attempts=0
        self.reset_early_gap()
        self.target_count=target_count
        if shadow_prefix and target_count!=10:raise ValueError('shadow prefix requires the ten-target simulation')
        self.shadow_prefix=bool(shadow_prefix);self.shadow_last_scan=None;self.shadow_counts={}
        self.phase='FOLLOW';self.last_fit=None;self.path=None;self.last_stamp=None
        self.centered=0;self.started=0;self.changed=0;self.waited=0
        self.reason='FOLLOW';self.commanded_frames=0
        self.side=0;self.spacing=.45;self.front_proxy=None;self.side_scans=0
        self.last_scan=None;self.return_started=0;self.return_completed=0
        self.prepared=0.;self.entry_fit=None;self.slow_entry_frames=0;self.guard_clearance=None
        self.prepare_required=.25;self.prepare_cap=self.ENTRY_SPEED
        self.gap_open_since=None;self.gap_open_retry_after=0
        self.gap_open_frames=0;self.gap_open_attempts=0;self.gap_open_timeouts=0;self.gap_open_to_change=0
        self.entry_front_gap=None
        self.stall_since=None;self.stall_elapsed_s=0.;self.stall_adjacent=False
        self.stall_qualified_frames=0;self.stall_max_s=0.;self.command_arc_clearance=None;self.arc_blocked_frames=0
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
        self.entry_block_reason=None;self.entry_rejection_detail=None;self.entry_shadow_status=None;self.entry_block_counts={};self.entry_candidate_rejection_counts={}
    def entry_fit_for_speed(self,follow,k,previous_speed):
        if follow is None:return None
        current=straight_fit(follow)
        # A foreground vehicle can hide the far portion of the current stripe.
        # Keep the long adjacent guide, parallel/boundary and swept-path gates.
        if current is None and self.target_count==10 and previous_speed<=.80 and abs(k)<=.35:
            current=straight_fit(follow,min_end=.90)
        return current
    def reset_early_gap(self):
        self.early_since=None;self.early_scan=None;self.early_samples=0
        self.early_sides=set();self.early_gap=None;self.early_ready=False

    def observe_early_gap(self,stamp,seq,gap,sides):
        # Only start making room earlier. This timer never grants steering.
        # Require a persistent side and a short, stable gap across new scans.
        if gap>=self.FLEET_ENTRY_GAP or not sides:
            self.reset_early_gap();return
        if (self.early_since is None or not self.early_sides.intersection(sides)
                or abs(gap-self.early_gap)>.06 or seq<self.early_scan):
            self.reset_early_gap()
            self.early_since=stamp;self.early_gap=gap;self.early_sides=sides.copy()
        self.early_sides.intersection_update(sides)
        if seq!=self.early_scan:
            self.early_scan=seq;self.early_samples+=1
        self.early_ready=self.early_samples>=8 and stamp-self.early_since>=1_000_000_000

    def reset_stall(self):
        self.reset_early_gap()
        self.stall_since=None;self.stall_elapsed_s=0.;self.stall_adjacent=False
        self.gap_open_since=None
    def observe_stall(self,v,w,state,stamp,follow,wide,yellow,guard,front_gap,near=()):
        """Observe a blocked current corridor and a parallel adjacent stripe.
        Short current observations can authorize deceleration only, not steering.
        No lead speed/identity or rear clearance is inferred from missing returns.
        """
        if self.target_count!=10 or state!='TRACKING' or v<=0 or follow is None:
            self.reset_stall();return None
        k=w/v
        gap=front_gap
        if gap is None or not 0.<=gap<=self.STALL_FRONT_MAX:
            self.reset_stall();return None
        self.entry_front_gap=gap
        current=straight_fit(follow)
        if current is None and abs(k)<=.35:current=straight_fit(follow,min_end=.90)
        if current is None or abs(current[0])>.10 or abs(current[1])>.15 or not entry_curvature_allowed(follow,k):
            self.reset_stall();return None
        # Parallel stripes with both boundaries currently supported; do not
        # request a gap at a narrowing, junction or unobserved adjacent corridor.
        pool=guides(wide)
        if lane_signature(yellow,current) is None:
            self.reset_stall();return pool
        if self.early_pass:
            sides=set()
            for q in pool:
                d=q[0]-current[0]
                if self.predictor is not None and (
                    (self.predictor.origin is not None and self.predictor.direction*d<=0)
                    or (self.predictor.short_candidate and not confirmed_target(q,wide,near))
                    or self.predictor.conflicts(q)):
                    continue
                if adjacent_available(q,current,yellow,guard):
                    sides.add(1 if d>0 else -1)
            if not sides:
                self.reset_stall();return pool
            if self.predictor is None:self.observe_early_gap(stamp,guard.seq,gap,sides)
        elif not any(adjacent_available(q,current,yellow,guard) for q in pool):
            self.reset_stall();return pool
        self.stall_adjacent=True
        if self.stall_since is None:self.stall_since=stamp
        self.stall_elapsed_s=(stamp-self.stall_since)/1e9
        self.stall_max_s=max(self.stall_max_s,self.stall_elapsed_s)
        self.stall_qualified_frames+=1
        return pool
    def following_target(self):
        # Speed shaping only. Half a second of lead travel beyond the
        # braking estimate is not a minimum distance for lateral entry.
        p=self.predictor
        return p.required+.5*p.moving_lower

    def stopped_pair(self):
        p=self.predictor
        return (p.moving_lower is not None and p.moving_lower<=.05
                and abs(p.closing)<=.08 and p.ego<=.12)

    def opening_speed(self,previous_speed,dt):
        deficit=max(0.,self.following_target()-self.predictor.gap)
        lead=self.predictor.moving_lower
        goal=lead-min(.40,max(.10,deficit),lead*.65)
        return min(previous_speed+.8*dt,goal)

    def follow_speed(self,v,w,state,previous_speed,dt):
        prediction=self.predictor
        if (prediction is not None and self.phase in ('FOLLOW','PREPARE') and
                state=='TRACKING' and v>0 and prediction.moving_lower is not None
                and (prediction.gap<self.following_target() or
                     (not prediction.allowed and prediction.ego<=.12))):
            # Preserve the opening through retry windows and blocked lanes.
            # Always speed-only, including during a merge. Never reverse.
            lead=prediction.moving_lower
            if not prediction.allowed and self.stopped_pair():
                self.reset_stall()
                self.phase='FOLLOW';self.prepared=0.;self.reason='HOLD_STOPPED_LEAD'
                return 0.,0.,'OVERTAKE_WAIT'
            if lead>.05 and dt>0:
                goal=self.opening_speed(previous_speed,dt)
                cap=min(v,max(goal,previous_speed-self.GAP_OPEN_DECEL*dt))
                if cap<v:prediction.counts["moving_gap_frames"]+=1
                w*=cap/v
                v=cap
        return v,w,state

    def gap_open(self,v,w,state,stamp,previous_speed,dt):
        if not self.stall_adjacent:return v,w,state
        if self.gap_open_since is None and self.stall_elapsed_s<self.STALL_WAIT_NS/1e9:
            if not self.early_ready and self.predictor is None:
                self.reason='FOLLOW_WAIT_CLEARANCE_5S';return v,w,state
        if stamp<self.gap_open_retry_after:
            self.reason='GAP_OPEN_COOLDOWN';return v,w,state
        if self.gap_open_since is None:
            if self.early_ready and self.stall_elapsed_s<self.STALL_WAIT_NS/1e9:
                self.early_gap_attempts+=1
            self.gap_open_since=stamp;self.gap_open_attempts+=1
        if stamp-self.gap_open_since>=self.GAP_OPEN_LIMIT_NS:
            self.reset_stall();self.gap_open_retry_after=stamp+1_000_000_000
            self.gap_open_timeouts+=1;self.reason='GAP_OPEN_TIMEOUT_FOLLOW';return v,w,state
        self.gap_open_frames+=1;self.reason='GAP_OPEN_FOR_OVERTAKE'
        # Avoid a sudden new braking demand in dense simulated traffic.
        # Final C1 braking may still reduce the speed immediately if needed.
        goal=self.GAP_OPEN_SPEED
        if self.predictor is not None and self.predictor.moving_lower is not None:
            goal=self.opening_speed(previous_speed,dt)
        cap=min(v,max(goal,previous_speed-self.GAP_OPEN_DECEL*dt))
        return cap,cap*w/v,state
    def creep_clear(self,fit,guard,previous_speed,age,delta):
        limit=creep_limit(self.predictor.gap)
        if not (limit>0 and 0<=previous_speed<=limit+1e-12 and max(age,abs(delta))<=CREEP_AGE
                and abs(fit[1])<=.12):return False
        forecast=self.predictor.opening_forecast(guard)
        if forecast is None:return False
        points,lead=forecast
        k=creep_curvature(fit,limit)
        if abs(k)<.1:return False
        # Forecast the first 1.5 s of the actual steering arc, not the whole
        # pass. Inflate the lead's observed rear face to at least 25 cm.
        t=np.linspace(0.,1.5,31)
        theta=k*max(previous_speed,self.predictor.ego,self.predictor.creep_target())*t
        c,s=np.cos(theta),np.sin(theta)
        y0=float(np.mean(points[:,1]))
        y=np.linspace(min(y0-.125,points[:,1].min()),max(y0+.125,points[:,1].max()),31)
        dx=(points[:,0].min()+lead*t-s/k)[:,None]
        dy=y[None,:]-((1.-c)/k)[:,None]
        u=c[:,None]*dx+s[:,None]*dy
        z=c[:,None]*dy-s[:,None]*dx
        clearance=np.hypot(np.maximum(0.,u-.38),np.maximum(0.,np.abs(z)-.125))
        # Include sample spacing, and require clearance to grow by the end.
        return bool(clearance.min()>=.14 and clearance[-1].min()>=.19)

    def cancel_pending_entry(self):
        if self.pending_entry is None:return
        self.pending_entry=None
        self.phase='FOLLOW'
        self.path=self.last_fit=self.target_signature=self.pending_signature=None
        self.centered_time=self.prepared=0.
        self.completion_pending=False
        self.reset_stall()
        self.reason='ENTRY_NOT_ISSUED'
        self.predictor.counts['entry_cancelled']+=1

    def pause_for_sensor_loss(self):
        self.creep_id=self.creep_seq=None
        self.cancel_pending_entry()
        # The next command must come from freshly validated ordinary camera
        # control, never a stale transition or an interrupted completion.
        if self.phase not in ('FOLLOW','MERGE_FOLLOW'):
            self.phase='MERGE_FOLLOW';self.merge_entries+=1;self.handoff_aborts+=1
        self.path=None;self.recovery_follow=None;self.last_fit=None
        self.front_proxy=None;self.side_scans=0;self.last_scan=None
        self.pending_signature=None;self.target_signature=None;self.recovery_deadline=None
        self.centered_time=0.;self.completion_pending=False;self.recovery_pending=False
        self.recovery_time=0.;self.merge_clear_time=0.;self.prepared=0.;self.blocked_since=None
        self.reset_stall();self.entry_front_gap=None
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
    def update(self,v,w,state,*,stamp,wide,follow,yellow,guard,age,delta,previous_speed,near=()):
        # An unacknowledged proposal must never survive to the next frame.
        self.cancel_pending_entry()
        self.creep_seq=None
        raw_dt=.03 if self.last_stamp is None else (stamp-self.last_stamp)/1e9
        dt=max(0.,min(.10,raw_dt))
        self.last_stamp=stamp;self.path=None;self.completion_pending=False;self.recovery_pending=False;self.recovery_follow=None
        healthy=guard.valid and 0<=age<=MAX_AGE and -.10<=delta<=MAX_AGE
        self.entry_front_gap=None;self.command_arc_clearance=None;self.entry_block_reason=None;self.entry_rejection_detail=None;self.entry_shadow_status=None
        if not healthy:
            self.reset_stall()
            if self.phase!='FOLLOW':
                self.prepared=0.;self.front_proxy=None;self.side_scans=0
                self.pending_signature=None;self.recovery_time=0.;self.merge_clear_time=0.
                return self.wait('STALE_SCAN')
            return v,w,state
        if raw_dt>.15 or raw_dt<0:
            self.reset_stall()
            self.centered_time=0.;self.prepared=0.;self.front_proxy=None;self.side_scans=0
            self.pending_signature=None;self.recovery_time=0.;self.merge_clear_time=0.
        prediction=self.predictor
        if self.creep_id is not None and (state!='TRACKING' or v<=0 or not 0<raw_dt<=.15
                or prediction.lead_id!=self.creep_id or prediction.opening_forecast(guard) is None):
            prediction.counts['close_motion_lost']+=1
            self.pause_for_sensor_loss()
            return self.wait('CLOSE_MOTION_LOST')
        if (prediction is not None and self.phase in ('FOLLOW','PREPARE')
                and prediction.gap is not None and prediction.gap<SAFETY_GAP
                and not math.isclose(prediction.gap,SAFETY_GAP,rel_tol=0.,abs_tol=1e-12)):
            self.phase='FOLLOW';self.prepared=0.;self.reset_stall()
            prediction.counts['below_search_floor']+=1
            return self.wait('BELOW_SEARCH_FLOOR')
        v,w,state=self.follow_speed(v,w,state,previous_speed,dt)
        if state=='OVERTAKE_WAIT' and self.reason=='HOLD_STOPPED_LEAD':return v,w,state
        if prediction is not None and prediction.origin is not None and self.phase in ('PASSING','FOLLOW','PREPARE'):
            original=[q for q in guides(wide) if same_lane_signature(prediction.origin,lane_signature(yellow,q))]
            prediction.return_check(len(original)==1,original[0] if original else None)
        if prediction is not None and self.phase in ('FOLLOW','PREPARE') and prediction.short_candidate:
            current=straight_fit(follow)
            if current is not None and any(.32<=abs(q[0]-current[0])<=.58 and
                    confirmed_target(q,wide,near) for q in guides(wide,2.10)):
                prediction.counts[prediction.reason]-=1
                prediction.allowed=True
                prediction.reason='LOCAL_CONFIRMED_TARGET'
                prediction.counts[prediction.reason]+=1
        if prediction is not None and self.phase in ('FOLLOW','PREPARE') and not prediction.allowed:
            if state=='TRACKING' and raw_dt>0 and raw_dt<=.15:
                prediction.retry(stamp)
            self.reset_stall()
            self.phase='FOLLOW';self.prepared=0.;self.reason=prediction.reason
            return v,w,state
        if self.front_proxy is not None and self.phase in ('PASSING','RETURNING'):
            # Count closing motion even when the current guide is temporarily lost.
            # No forward credit after a missed frame or during a stopped command.
            self.front_proxy+=(self.TARGET_MAX-self.EGO_FACTOR*max(0.,previous_speed))*dt
        if self.phase=='RETURN_COMPLETE':self.phase='FOLLOW'
        # Current observations and command are immutable within this update.
        # The ten-target stall, trigger and entry checks previously repeated
        # the same costly swept-gap query. Reuse within this frame only.
        fits=None;front_gap=None;front_checked=False;current=None;fit_checked=False
        if self.phase in ('FOLLOW','PREPARE'):
            if self.target_count==10 and state=='TRACKING' and v>0 and follow is not None:
                front_gap=observed_front_conflict(guard,follow,w/v);front_checked=True
            fits=self.observe_stall(v,w,state,stamp,follow,wide,yellow,guard,front_gap,near)
        else:self.reset_stall()
        # Ordinary driving does not fit adjacent stripes or generate an
        # overtaking path until the current forward corridor is obstructed.
        if self.phase in ('FOLLOW','PREPARE'):
            if stamp<self.retry_after:
                self.phase='FOLLOW';self.reason='FOLLOW_ABORT_COOLDOWN';return v,w,state
            current=self.entry_fit_for_speed(follow,w/v,previous_speed) if v>0 else None
            fit_checked=True
            eligible=state=='TRACKING' and v>0 and current is not None and abs(current[0])<=.10 and abs(current[1])<=.15 and entry_curvature_allowed(follow,w/v)
            if eligible and not front_checked:
                front_gap=observed_front_conflict(guard,follow,w/v);front_checked=True
            gap=front_gap if eligible else None
            if gap is not None:self.entry_front_gap=gap
            min_trigger=0. if self.target_count==10 else .85
            if gap is None or not min_trigger<=gap<=4.:
                self.phase='FOLLOW';self.prepared=0.;self.no_front_frames+=1
                self.reason='FOLLOW' if eligible else 'FOLLOW_NO_STABLE_CURRENT_GUIDE'
                # The stricter lane-change fit may be unavailable while the
                # short, observed current stripe still permits straight deceleration.
                if self.stall_adjacent:return self.gap_open(v,w,state,stamp,previous_speed,dt)
                self.gap_open_since=None
                return v,w,state
        if fits is None:fits=guides(wide)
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
            if not fit_checked:current=self.entry_fit_for_speed(follow,w/v,previous_speed)
            if current is None or abs(current[0])>.10 or abs(current[1])>.15 or not entry_curvature_allowed(follow,w/v):
                if preparing:return self.wait('PREPARE_CURRENT_GUIDE_UNCERTAIN')
                return v,w,state
            gap=front_gap if front_checked else observed_front_conflict(guard,follow,w/v)
            self.entry_front_gap=gap
            adaptive=self.target_count==10
            if gap is None or not (0. if adaptive else .85)<=gap<=4.:
                self.gap_open_since=None
                self.phase='FOLLOW';self.prepared=0
                return v,w,state
            if prediction is not None and (not prediction.allowed or prediction.gap is None or not math.isfinite(prediction.gap) or abs(prediction.gap-gap)>.20):
                self.phase='FOLLOW';self.prepared=0.;self.reset_stall()
                self.reason='FOLLOW_PREDICTION_MISMATCH'
                return v,w,state
            # Search on the tracked body gap, not the padded/discretized
            # swept distance. Never round up a clearance for motion.
            if prediction is not None:
                prediction.counts['search_frames']+=1
            self.front_trigger_frames+=1
            options=[];details=[]
            for fit in fits:
                d=fit[0]-current[0]
                detail=[]
                rejection=adjacent_rejection(fit,current,yellow,guard,detail=detail)
                if rejection is None and prediction is not None:
                    # Check the full observed lateral move including front overhang.
                    if prediction.short_candidate and not confirmed_target(fit,wide,near):
                        rejection='TARGET_NOT_CONFIRMED'
                    elif not any(abs(q[0]-fit[0])<.035 and abs(q[1]-fit[1])<.06
                               for q in guides(wide,2.05)):
                        rejection='SHORT_TARGET_GUIDE'
                if rejection is None and prediction is not None and prediction.origin is not None:
                    # Do not reclassify a blind return as a successive pass.
                    if prediction.direction*d<=0:
                        rejection='RETURN_REAR_UNKNOWN'
                if rejection is None and prediction is not None and prediction.conflicts(fit):
                    rejection='PREDICTED_ADJACENT_CONFLICT'
                if rejection is None:
                    path=transition(*fit)
                    if prediction is not None:prediction.counts['paths_checked']+=1
                    if self.safe(path,yellow,guard):
                        options.append((abs(abs(d)-.45),fit,path,d,False))
                    elif (prediction is not None and prediction.close_pass and state=='TRACKING' and v>0
                          and self.target_count==10 and 0<raw_dt<=.15
                          and self.candidate_rejection=='OBSTACLE_CLEARANCE'
                          and self.creep_clear(fit,guard,previous_speed,age,delta)):
                        options.append((10.+abs(abs(d)-.45),fit,path,d,True))
                    else:rejection='TRANSITION_'+str(self.candidate_rejection or 'UNKNOWN')
                if rejection is not None:
                    details.append(f'{d:+.3f}:{rejection}'+(':'+','.join(detail) if detail else ''))
                    self.entry_candidate_rejection_counts[rejection]=self.entry_candidate_rejection_counts.get(rejection,0)+1
            if prediction is None:
                too_close=adaptive and gap<self.FLEET_ENTRY_GAP
            else:
                # Independent motion veto even when a path was generated.
                too_close=(prediction.gap<SAFETY_GAP or prediction.required is None
                           or not math.isfinite(prediction.required)
                           or prediction.gap<prediction.required)
            if not options or too_close:
                self.entry_block_reason=('FRONT_GAP_TOO_SHORT' if options and too_close else
                                         'NO_WIDE_GUIDES' if not fits else 'NO_SAFE_ADJACENT')
                self.entry_block_counts[self.entry_block_reason]=self.entry_block_counts.get(self.entry_block_reason,0)+1
                self.entry_rejection_detail=('FRONT_GAP_TOO_SHORT' if options and too_close else
                                             '|'.join(details) or self.entry_block_reason)
                # Once per distinct scan, evaluate the alternative prefix
                # without ever feeding it to options, path, steering or speed.
                if self.shadow_prefix and not options and self.shadow_last_scan!=guard.seq:
                    self.shadow_last_scan=guard.seq
                    self.entry_shadow_status=shadow_prefix_candidate(
                        wide,near,fits,current,yellow,guard,prediction.gap if prediction is not None else gap,
                        minimum=SAFETY_GAP if prediction is not None else self.FLEET_ENTRY_GAP)
                    self.shadow_counts[self.entry_shadow_status]=self.shadow_counts.get(self.entry_shadow_status,0)+1
                self.phase='FOLLOW';self.prepared=0
                if prediction is not None and self.stopped_pair():
                    self.reset_stall()
                    return self.wait('HOLD_STOPPED_LEAD')
                if prediction is not None and prediction.cap==0.:
                    self.reset_stall()
                    return self.wait('NO_BRAKING_MARGIN')
                if prediction is not None and not self.stall_adjacent:
                    self.reason='FOLLOW_NO_PREDICTED_OPTION'
                    return v,w,state
                if adaptive and self.stall_adjacent:
                    return self.gap_open(v,w,state,stamp,previous_speed,dt)
                self.gap_open_since=None
                self.no_adjacent_frames+=1
                self.reason='NO_OBSERVED_SAFE_ADJACENT_GUIDE';return v,w,state
            options.sort(key=lambda item:item[0])
            _,fit,plan,d,creep=options[0]
            entry_cap=self.ENTRY_SPEED
            if previous_speed>entry_cap or preparing:
                if not preparing or entry_cap<self.prepare_cap:
                    self.prepared=0.;self.entry_fit=fit;self.prepare_cap=entry_cap
                    self.prepare_required=max(.25,(previous_speed-entry_cap)/1.5+.25)
                self.phase='PREPARE';self.slow_entry_frames+=1
                self.prepared=self.prepared+dt if previous_speed<=self.prepare_cap else 0.
                if self.prepared<self.prepare_required:
                    cap=min(v,self.prepare_cap);return cap,cap*w/v,state
            if self.gap_open_since is not None:self.gap_open_to_change+=1
            self.reset_stall()
            if prediction is not None:
                origin=lane_signature(yellow,current)
                if origin is None:
                    self.phase='FOLLOW';self.reason='FOLLOW_ORIGIN_UNKNOWN'
                    return v,w,state
                self.pending_entry=(origin,1 if d>0 else -1)
                if creep:self.creep_seq=guard.seq
            self.candidate_generated+=1
            self.last_fit=fit;self.path=plan
            self.target_signature=lane_signature(yellow,fit);self.pending_signature=None
            self.side=1 if d>0 else -1;self.spacing=abs(d)
            self.phase='CHANGING'
            if prediction is None:self.started+=1
            self.centered=0;self.centered_time=0.;self.blocked_since=None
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
            if not options and self.creep_id is not None:
                self.pause_for_sensor_loss()
                return self.wait('CLOSE_GUIDE_LOST')
            if not options:
                return self.abort_or_wait(v,w,state,follow,yellow,guard,previous_speed,near,dt,'TARGET_GUIDE_LOST')
            fit=options[0]
            if self.creep_id is None and prediction is not None and self.phase=='CHANGING' and (
                    prediction.seq!=guard.seq or prediction.conflicts(fit,include_lead=True)):
                return self.abort_or_wait(v,w,state,follow,yellow,guard,previous_speed,near,dt,'UPDATED_TRAFFIC_CONFLICT')
            path=transition(*fit,horizon=local[1] if local is not None else .90 if short else 1.65)
            if self.creep_id is not None:
                if (short or not any(abs(q[0]-fit[0])<.035 and abs(q[1]-fit[1])<.06 for q in guides(wide,2.05))
                        or not same_lane_signature(self.target_signature,lane_signature(yellow,fit))
                        or prediction.conflicts(fit,include_lead=True)
                        or not self.creep_clear(fit,guard,previous_speed,age,delta)):
                    self.pause_for_sensor_loss()
                    return self.wait('CLOSE_GUIDE_OR_TRAFFIC_LOST')
                if self.safe(path,yellow,guard,required=2):
                    self.creep_id=None
                    prediction.counts['close_static_handoff']+=1
                elif self.candidate_rejection=='OBSTACLE_CLEARANCE':
                    self.creep_seq=guard.seq
                else:
                    self.pause_for_sensor_loss()
                    return self.wait('CLOSE_BOUNDARY_LOST')
            elif not self.safe(path,yellow,guard,required=1):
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
        if self.creep_seq is not None:
            ceiling=creep_limit(prediction.gap)
            if ceiling<=0:return self.wait('CLOSE_INVALID_GAP')
            k=creep_curvature(self.last_fit,ceiling)
            speed=min(speed,prediction.creep_target(),v)
            self.reason='CLOSE_PREDICTED_PREFIX'
        if speed<=0:return self.wait('WAIT_SPEED_RAMP')
        # Check actual commanded arc against the conservative yellow envelope,
        # including estimated braking distance. Do not blindly trust the display path.
        horizon=min(1.35,max(.35,previous_speed*.35+previous_speed**2/3.+.15))
        boundary=boundary_support(yellow,self.last_fit)
        if boundary is None:
            boundary=yellow
            speed=min(speed,.45)
        if boundary is None or len(boundary)<8:
            return self.abort_or_wait(v,w,state,follow,yellow,guard,previous_speed,near,dt,'YELLOW_SUPPORT_LOST')
        self.guard_clearance=yellow_arc_clearance(boundary,k,horizon,cap=.15,step=.025)
        if self.guard_clearance<.055 and self.creep_seq is not None:
            return self.wait('CLOSE_YELLOW_VETO')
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
            _,k,self.guard_clearance=min(alternatives);speed=min(speed,.45)
        if self.target_count==10 and self.phase=='CHANGING':
            # The cubic display path and commanded curvature may disagree.
            # Check the actual forward arc against all currently observed returns.
            s=max(previous_speed,speed)
            # Creep validates a short executable prefix against frozen
            # points plus the independent all-point C1 stop bound.
            if self.creep_seq is not None:
                # Check the complete braking arc even at the maximum scan age.
                horizon=max(.04,creep_stop_travel(max(s,prediction.ego),CREEP_AGE))
            else:
                horizon=min(1.65,max(.35,s*.35+s*s/3.+.15))
            q=np.linspace(0.,horizon,50)
            arc=np.column_stack((q if abs(k)<1e-8 else np.sin(k*q)/k,
                                 np.zeros_like(q) if abs(k)<1e-8 else (1-np.cos(k*q))/k))
            self.command_arc_clearance=path_clearance(guard.points,arc)
            if self.command_arc_clearance<.13:
                self.arc_blocked_frames+=1
                if self.creep_seq is not None:return self.wait('CLOSE_ARC_VETO')
                return self.abort_or_wait(v,w,state,follow,yellow,guard,previous_speed,near,dt,'COMMAND_ARC_OBSTACLE_CLEARANCE')
        if self.pending_entry is not None and k*self.side<=0:
            self.cancel_pending_entry()
            return self.wait('ENTRY_DIRECTION_UNCONFIRMED')
        self.blocked_since=None;self.commanded_frames+=1
        return speed,speed*k,'TRACKING'
    def confirm_command(self,accepted,speed,state,dt,yaw_rate=0.):
        if self.predictor is not None:
            interrupted=not accepted or state in ('STALE_FRAME','COMMAND_REJECTED','LIDAR_UNAVAILABLE','LIDAR_RECOVERY_WAIT')
            if self.pending_entry is not None:
                origin,direction=self.pending_entry
                if (not interrupted and self.phase=='CHANGING' and self.path is not None
                        and state=='TRACKING' and speed>0 and yaw_rate*direction>0):
                    if self.creep_seq is not None:
                        self.creep_id=self.predictor.lead_id
                        self.predictor.counts['close_entries']+=1
                    self.predictor.begin(origin,direction)
                    self.pending_entry=None
                    self.started+=1
                else:
                    self.cancel_pending_entry()
            if (self.creep_id is not None and self.creep_seq is not None
                    and not interrupted and state=='TRACKING' and speed>0):
                self.predictor.close_peak=max(self.predictor.close_peak,float(speed))
            if self.creep_id is not None and (speed<=0 or state!='TRACKING' or interrupted):
                self.pause_for_sensor_loss()
            if interrupted:
                if self.phase in ('CHANGING','PASSING','PREPARE'):
                    self.pause_for_sensor_loss()
                self.predictor.reset()
        # Never accumulate a 5 s blockage across rejected or stale commands.
        if self.target_count==10 and (not accepted or state in ('STALE_FRAME','COMMAND_REJECTED','LIDAR_UNAVAILABLE','LIDAR_RECOVERY_WAIT')):
            self.reset_stall()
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
            if self.phase=='CHANGING':
                self.phase='PASSING';self.changed+=1
                if self.predictor is not None:self.predictor.aligned(self.last_stamp)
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
            experimental_stall_qualified_frames=self.stall_qualified_frames,experimental_stall_max_s=self.stall_max_s,
            experimental_command_arc_blocked_frames=self.arc_blocked_frames,
            experimental_early_pass=self.early_pass,experimental_early_gap_attempts=self.early_gap_attempts,
            experimental_gap_open_attempts=self.gap_open_attempts,experimental_gap_open_frames=self.gap_open_frames,
            experimental_gap_open_timeouts=self.gap_open_timeouts,experimental_gap_open_to_change=self.gap_open_to_change,
            experimental_front_trigger_frames=self.front_trigger_frames,experimental_overtake_paths_activated=self.candidate_generated,
            experimental_no_front_frames=self.no_front_frames,experimental_no_adjacent_frames=self.no_adjacent_frames,
            experimental_shadow_prefix_enabled=self.shadow_prefix,experimental_shadow_prefix_counts=self.shadow_counts,
            experimental_entry_block_counts=self.entry_block_counts,experimental_entry_candidate_rejection_counts=self.entry_candidate_rejection_counts,
            experimental_recovered_lane_changes=self.recovered_changes,experimental_recovery_identity_frames=self.recovery_identity_frames,
            experimental_recovery_identity_expired=self.recovery_identity_expired,experimental_base_handoff_frames=self.base_handoff_frames,experimental_early_base_frames=self.early_base_frames,experimental_near_abort_frames=self.near_abort_frames,experimental_local_guide_recovered=self.local_recovered,
            experimental_blocked_aborts=self.blocked_aborts,experimental_maneuver_aborts=self.handoff_aborts,experimental_merge_entries=self.merge_entries,experimental_merge_follow_frames=self.merge_follow_frames,
            experimental_merge_wait_frames=self.merge_wait_frames,experimental_merge_rearmed=self.merge_released,
            return_progress_source='SIDE_SCAN_AND_UNVERIFIED_COMMAND_PROXY' if self.target_count==1 else 'DISABLED_MULTI_TARGET',
            return_allowed=False)
