"""Opt-in camera-only branch continuity, conservative preview and recovery."""
import math
import numpy as np
from stage60_camera_control import command,MAX_SPEED as BASE_SPEED
from moving_camera_control import candidates,matched_wide,CAMERA_X
from stage67_camera_control import plan,ACCEL,BRAKE

def arrays(paths):
    return [(p,a[0]) for p in paths if (a:=candidates([p]))]

def overlap(a,b):
    # Compare a shared forward prefix, not a distant branch endpoint.
    lo=max(a[0,0],b[0,0]);hi=min(a[-1,0],b[-1,0],lo+.65)
    if hi-lo<.18 or min(np.diff(a[:,0]).min(),np.diff(b[:,0]).min())<-.005:return None
    x=np.linspace(lo,hi,9)
    return np.abs(np.interp(x,a[:,0],a[:,1])-np.interp(x,b[:,0],b[:,1]))

def wide_match(a,wide):
    ranked=[]
    for p,b in arrays(wide):
        d=overlap(a,b)
        if d is not None and d.max()<=.075:ranked.append((float(np.mean(d)),p))
    ranked.sort(key=lambda z:z[0])
    if len(ranked)==1 or (len(ranked)>1 and ranked[1][0]-ranked[0][0]>=.025):return ranked[0][1]
    return None

def raster_corroborates(a,observation):
    """Confirm a wide stripe against contiguous CURRENT near-mask evidence.
    No extrapolation and no acceptance of invalid or ambiguous rows.
    Coordinates are camera BEV, not rear axle or global map.
    """
    if observation is None:return False
    mask,valid,res=observation
    if mask.ndim!=2 or mask.shape!=valid.shape or not math.isfinite(res) or res<=0:return False
    if len(a)<4 or not np.isfinite(a).all() or np.any(np.diff(a[:,0])<-.005):return False
    h,w=mask.shape
    lo=max(.285,float(a[0,0]));hi=min(.90,float(a[-1,0]),(h-.5)*res)
    if lo>.43 or hi-lo<.30:return False
    # Use actual row centers and require a continuous .30m prefix.
    rows=np.unique(np.rint(h-.5-np.linspace(lo,lo+.30,13)/res).astype(int))
    if len(rows)!=13 or rows.min()<0 or rows.max()>=h:return False
    for row in rows:
        x=(h-row-.5)*res
        if x<a[0,0]-.5*res or x>a[-1,0]+.5*res:return False
        y=float(np.interp(x,a[:,0],a[:,1]))
        center=w/2-y/res-.5
        left=max(0,int(math.floor(center-.11/res)))
        right=min(w,int(math.ceil(center+.11/res))+1)
        if right<=left:return False
        cols=np.flatnonzero((mask[row,left:right]>0)&(valid[row,left:right]==255))+left
        runs=np.split(cols,np.flatnonzero(np.diff(cols)>1)+1)
        matches=[]
        for run in runs:
            if not len(run):continue
            width=len(run)*res
            if .010<=width<=.085 and abs(float(np.mean(run))-center)*res<=.025:
                matches.append(run)
        if len(matches)!=1:return False
        # An adjacent plausible stripe near the same predicted location is
        # ambiguous; cropped runs at search edge cannot certify a match.
        run=matches[0]
        if run[0]<=left or run[-1]>=right-1:return False
        if any(len(r) and r is not run and abs(float(np.mean(r))-center)*res<=.065 for r in runs):return False
    return True

def strong_branch_prefix(a,wide,anchor,k,preview,boundary_visible):
    if wide is None or anchor is None or not boundary_visible or abs(k)>.45 or preview<1.20:return False
    if abs(float(a[0,1])-anchor)>.04:return False
    d=overlap(a,wide)
    return d is not None and float(d.max())<=.025

def trace_near_prefix(observation,anchor):
    """Re-extract a connected white prefix from fresh near BEV rows.
    Never interpolate across missing rows, use old geometry, or select a
    competing stripe at an ambiguous junction.
    """
    if observation is None or anchor is None or not math.isfinite(anchor) or abs(anchor)>.20:return None
    mask,valid,res=observation
    if mask.ndim!=2 or mask.shape!=valid.shape or not math.isfinite(res) or res<=0:return None
    h,w=mask.shape;step=max(1,round(.015/res));points=[];last=float(anchor)
    for row in range(h-1-round(.285/res),-1,-step):
        x=(h-row-.5)*res
        if x>.95:break
        center=w/2-last/res-.5
        left=max(0,int(math.floor(center-.12/res)));right=min(w,int(math.ceil(center+.12/res))+1)
        if right<=left:break
        cols=np.flatnonzero((mask[row,left:right]>0)&(valid[row,left:right]==255))+left
        runs=np.split(cols,np.flatnonzero(np.diff(cols)>1)+1)
        pool=[]
        for run in runs:
            if not len(run) or run[0]<=left or run[-1]>=right-1:continue
            y=(w/2-float(np.mean(run))-.5)*res
            if .010<=len(run)*res<=.085 and abs(y-last)<=(.065 if not points else .032):
                pool.append((abs(y-last),y))
        pool.sort()
        if len(pool)!=1:
            if points or len(pool)>1 or x>.38:break
            continue
        last=pool[0][1];points.append((x,last))
    if len(points)<18:return None
    a=np.asarray(points,float);length=float(np.linalg.norm(np.diff(a,axis=0),axis=1).sum())
    if a[-1,0]-a[0,0]<.30 or np.linalg.norm(a[-1]+[.1285,0.])<.65:return None
    p=dict(points_xy_m=a.tolist(),length_m=length)
    return (p,a) if command([p],BASE_SPEED)[2]=='TRACKING' else None

def unique_reseed(observation,anchor,wide,previous_k):
    seed=trace_near_prefix(observation,anchor)
    if seed is None:return None,'NO_NEAR_PREFIX'
    p,a=seed;pool=[]
    for q,b in arrays(wide):
        d=overlap(a,b)
        if d is not None and d.max()<=.035:pool.append((q,b))
    if len(pool)!=1:return None,'WIDE_AMBIGUOUS_OR_MISSING'
    q,b=pool[0]
    v,w,state=command([p],BASE_SPEED)
    if state!='TRACKING' or abs(w/v-previous_k)>.65:return None,'CURVATURE_DISAGREEMENT'
    if matched_wide(a,[q]) is None:return None,'WIDE_PREFIX_MISMATCH'
    return (p,a,q),'RESEEDED'

def common_observed_prefix(seed,wide):
    """Conservative common prefix of current, near-corroborated wide paths.
    Reject missing or conflicting steering support. Do not use a branch tail
    that has not been disambiguated. Keep all plausible alternatives in the
    comparison rather than selecting the highest score.
    """
    if len(seed)<4 or np.any(np.diff(seed[:,0])<=0):return None,'INVALID_SEED'
    pool=[]
    for p,b in arrays(wide):
        if np.any(np.diff(b[:,0])<=0):continue
        lo=max(float(seed[0,0]),float(b[0,0]))
        hi=min(float(seed[-1,0]),float(b[-1,0]))
        if hi-lo<.18 or lo>seed[0,0]+.075:continue
        t=np.linspace(lo,lo+.18,9)
        d=np.abs(np.interp(t,seed[:,0],seed[:,1])-np.interp(t,b[:,0],b[:,1]))
        if d.max()<=.035:pool.append(b)
    if not pool:return None,'WIDE_MISSING'
    if len(pool)==1:return None,'WIDE_SINGLE_NOT_FULL_MATCH'
    lo=max(float(seed[0,0]),max(float(b[0,0]) for b in pool))
    hi=min(float(seed[-1,0]),min(float(b[-1,0]) for b in pool))
    if lo>seed[0,0]+.075 or hi-lo<.30:return None,'COMMON_TOO_SHORT'
    # Sample the near trace itself; retain only the consecutive observed
    # prefix that agrees with every plausible wide alternative.
    a=seed[(seed[:,0]>=lo)&(seed[:,0]<=hi)]
    if len(a)<4:return None,'COMMON_TOO_SHORT'
    ys=np.stack([np.interp(a[:,0],b[:,0],b[:,1]) for b in pool])
    bad=np.flatnonzero((np.max(np.abs(ys-a[:,1]),axis=0)>.035)|
                       (np.ptp(ys,axis=0)>.025))
    if len(bad):a=a[:int(bad[0])]
    if len(a)<4 or a[-1,0]-a[0,0]<.30 or np.linalg.norm(a[-1]+[CAMERA_X,0.])<.65:
        return None,'COMMON_DIVERGES_BEFORE_LOOKAHEAD'
    p=dict(points_xy_m=a.tolist(),length_m=float(np.linalg.norm(np.diff(a,axis=0),axis=1).sum()))
    if command([p],BASE_SPEED)[2]!='TRACKING':return None,'COMMON_TARGET_UNSAFE'
    return (p,a),'COMMON_PREFIX'

def reseed_with_common(observation,anchor,wide,previous_k):
    result,reason=unique_reseed(observation,anchor,wide,previous_k)
    if result is not None or reason!='WIDE_AMBIGUOUS_OR_MISSING':return result,reason
    seed=trace_near_prefix(observation,anchor)
    if seed is None:return None,'NO_NEAR_PREFIX'
    common,reason=common_observed_prefix(seed[1],wide)
    if common is None:return None,reason
    p,a=common;v,w,state=command([p],BASE_SPEED)
    if state!='TRACKING' or abs(w/v-previous_k)>.65:return None,'CURVATURE_DISAGREEMENT'
    # Use only the corroborated prefix for both planner inputs. Never expose
    # arbitrary distant branch tails to the velocity planner.
    return (p,a,p),'COMMON_PREFIX'

def near_only_reseed(observation,anchor,near,wide,previous_k):
    """Fresh observed near stripe only; never fabricate far preview.
    Permit a short, bounded recovery when a matching wide path is missing.
    """
    seed=trace_near_prefix(observation,anchor)
    if seed is None:return None,'NO_NEAR_PREFIX'
    p,a=seed
    if abs(a[0,1]-anchor)>.045 or a[-1,0]-a[0,0]<.38:
        return None,'NEAR_SUPPORT_SHORT'
    v,w,state=command([p],BASE_SPEED)
    if state!='TRACKING' or abs(w/v-previous_k)>.45:
        return None,'NEAR_CURVATURE_DISAGREEMENT'
    # Contradictory plausible near or wide geometry is not a missing path.
    # An adjacent stripe with a distinctly different start is not a candidate.
    for _,b in list(near)+arrays(wide):
        if abs(float(b[0,1])-anchor)>.09:continue
        d=overlap(a,b)
        if d is not None and d.max()>.055:
            return None,'NEAR_CONFLICT'
        if d is None and b[0,0]<=a[0,0]+.075:
            return None,'NEAR_CONFLICT'
    support=float(np.linalg.norm(a[-1]+[CAMERA_X,0.]))
    if support<.78:return None,'NEAR_SUPPORT_SHORT'
    # Conservative distance budget: subtract front envelope (.38m) and
    # latency/uncertainty reserve (.25m). No clearance beyond observed stripe.
    # This uses the existing provisional deceleration, not certified braking.
    cap=min(1.10,math.sqrt(2*BRAKE*max(0.,support-.63)))
    if cap<=.30:return None,'NEAR_BRAKE_SUPPORT_SHORT'
    return (p,a,cap),'NEAR_ONLY'

def confirmed_merge_preview(a,p,wide,anchor,previous_k):
    """Bound a recovered guide using continuous, current near/wide geometry.
    Any plausible competing observed prefix vetoes the speed promotion.
    """
    pool=arrays([p])
    if not pool or anchor is None or abs(float(a[0,1])-anchor)>.045:return None
    b=pool[0][1]
    if b[0,0]>.45 or b[-1,0]<1.40 or np.any(np.diff(b[:,0])<=0.) or np.max(np.linalg.norm(np.diff(b,axis=0),axis=1))>.10:return None
    lo=max(float(a[0,0]),float(b[0,0]));hi=min(float(a[-1,0]),float(b[-1,0]))
    if hi-lo<.35:return None
    x=np.linspace(lo,hi,20)
    if np.max(np.abs(np.interp(x,a[:,0],a[:,1])-np.interp(x,b[:,0],b[:,1])))>.035:return None
    nv,nw,state=command([dict(points_xy_m=a.tolist(),length_m=float(np.linalg.norm(np.diff(a,axis=0),axis=1).sum()))],BASE_SPEED)
    if state!='TRACKING' or abs(nw/nv-previous_k)>.45:return None
    if matched_wide(a,[p]) is None:return None
    for other,c in arrays(wide):
        if other is p or abs(float(c[0,1])-anchor)>.09:continue
        lo=max(float(b[0,0]),float(c[0,0]));hi=min(float(b[-1,0]),float(c[-1,0]))
        if hi-lo<.18:return None
        x=np.linspace(lo,hi,max(9,round((hi-lo)/.035)))
        if np.max(np.abs(np.interp(x,b[:,0],b[:,1])-np.interp(x,c[:,0],c[:,1])))>.035:return None
    support=float(np.linalg.norm(b[0]+[CAMERA_X,0.])+np.linalg.norm(np.diff(b,axis=0),axis=1).sum())
    # Retain the existing raw/near recovery stopping reserve, but credit only
    # the longer currently observed path. Stage71 curvature and ramp still apply.
    cap=min(1.95,math.sqrt(2*BRAKE*max(0.,support-.63)))
    return cap if cap>1.10 else None

def observed_merge_distance(selected,wide):
    """Current camera-only convergence of two distinct observed stripes.
    A split, parallel alternatives, or a missing common tail is not a merge.
    """
    a=np.asarray(selected,float)
    result=[]
    for _,c in arrays(wide):
        if len(a)<8 or len(c)<8 or np.any(np.diff(a[:,0])<=0.) or np.any(np.diff(c[:,0])<=0.):continue
        lo=max(float(a[0,0]),float(c[0,0]),.30);hi=min(float(a[-1,0]),float(c[-1,0]),2.0)
        if hi-lo<.40 or lo>.60:continue
        x=np.linspace(lo,hi,50)
        delta=np.interp(x,c[:,0],c[:,1])-np.interp(x,a[:,0],a[:,1])
        sign=np.sign(delta[0]);d=sign*delta
        if not .15<=d[0]<=.60 or np.any(d<-.04):continue
        joins=np.flatnonzero(d<=.055)
        if not len(joins):continue
        j=int(joins[0])
        if j<4 or hi-x[j]<.20 or np.max(np.abs(d[j:]))>.075:continue
        if np.max(np.diff(d[:j+1]))>.035:continue
        result.append(float(x[j]+CAMERA_X))
    return min(result) if result else None

class BranchControl:
    def __init__(self,base,enhanced=False,merge_fast=False,reseed=False,common_prefix=False,near_only=False,raw_merge=False,merge_preview=False,merge_priority=False):
        self.base=base;self.enhanced=enhanced;self.anchor=None;self.previous_k=0.;self.v=0.;self.stamp=None
        self.selected=0;self.recovered=0;self.guarded=0
        self.reason='BASE'
        self.merge_fast=bool(merge_fast);self.last_tracking=None
        self.raster_streak=0;self.raster_confirmed_frames=0;self.fast_branch_frames=0
        self.reseed=bool(reseed);self.reseed_attempts=0;self.reseed_frames=0;self.reseed_reason='NOT_NEEDED'
        self.common_prefix=bool(common_prefix);self.common_frames=0
        self.near_only=bool(near_only);self.near_only_frames=0;self.near_only_attempts=0
        self.raw_merge=bool(raw_merge);self.raw_attempts=0;self.raw_frames=0;self.raw_joined_frames=0;self.raw_streak=0;self.raw_previous=None;self.raw_last=None
        self.merge_preview=bool(merge_preview);self.preview_streak=0;self.preview_previous=None;self.preview_last=None
        self.preview_cap=None;self.preview_frames=0;self.preview_raw_frames=0
        self.merge_priority=bool(merge_priority);self.merge_distance=None;self.priority_v=None;self.priority_limit=None;self.priority_k=None
    def update(self,paths,speed,wide,stamp,boundary_visible=False,near_observation=None,raw_observations=None):
        dt=.03 if self.stamp is None else max(0.,min(.15,(stamp-self.stamp)/1e9))
        fresh=self.stamp is not None and 0<stamp-self.stamp<=150_000_000
        self.stamp=stamp;self.reason='BASE';self.merge_distance=None;self.priority_v=None;self.priority_limit=None;self.priority_k=None
        previous_anchor=self.anchor;previous_streak=self.raster_streak if fresh else 0
        self.raster_streak=0;self.reseed_reason='NOT_NEEDED'
        near=[(p,a) for p,a in arrays(paths) if abs(a[0,1])<=.20]
        chosen=None;matched=None
        if len(near)==1:chosen=near[0]
        elif len(near)>1 and fresh and self.anchor is not None:
            ranked=[]
            for p,a in near:
                v,w,state=command([p],BASE_SPEED)
                b=wide_match(a,wide)
                if state!='TRACKING' or b is None or abs(a[0,1]-self.anchor)>.09:continue
                score=abs(a[0,1]-self.anchor)+.055*abs(w/v-self.previous_k)
                ranked.append((score,p,a,b))
            ranked.sort(key=lambda z:z[0])
            # If two proposed branches are genuinely indistinguishable over the
            # observed steering prefix, accept the common direction only.
            equivalent=False
            if self.enhanced and len(ranked)>1 and boundary_visible:
                close=[r for r in ranked[1:] if r[0]-ranked[0][0]<=.025]
                equivalent=bool(close) and all((d:=overlap(ranked[0][2],r[2])) is not None and d.max()<=.020 for r in close)
            if ranked and (len(ranked)==1 or ranked[1][0]-ranked[0][0]>.025 or equivalent):
                _,p,a,matched=ranked[0];chosen=(p,a);self.selected+=1;self.reason='BRANCH_CONTINUITY'
        near_in=paths;wide_in=wide
        if chosen is not None:
            p,a=chosen
            if len(near)>1:near_in=[p]
            if matched is None and matched_wide(a,wide) is None:matched=wide_match(a,wide)
            if matched is not None:
                wide_in=[matched];self.reason='BRANCH_CONTINUITY'
        reseeded=False;near_only_cap=None;raw_accepted=False
        recent_preview=self.merge_preview and self.preview_last is not None and fresh and 0<stamp-self.preview_last<=150_000_000
        recent_tracking=self.last_tracking is not None and 0<stamp-self.last_tracking<=500_000_000
        if self.reseed and fresh and boundary_visible and (recent_tracking or recent_preview) and command(near_in,BASE_SPEED)[2] in ('CENTRAL_PATH_UNCERTAIN','LOOKAHEAD_NOT_OBSERVED'):
            self.reseed_attempts+=1
            recover=reseed_with_common if self.common_prefix else unique_reseed
            result,self.reseed_reason=recover(near_observation,previous_anchor,wide,self.previous_k)
            if self.near_only and result is None and self.reseed_reason=='WIDE_MISSING':
                self.near_only_attempts+=1
                local,self.reseed_reason=near_only_reseed(near_observation,previous_anchor,near,wide,self.previous_k)
                if local is not None:
                    p,a,near_only_cap=local
                    near_in=[p];wide_in=[];chosen=(p,a);reseeded=True
            if result is not None:
                p,a,matched=result
                # Reject contradicting central candidates unless their observed
                # shared prefix agrees with the new seed.
                if near and not any((d:=overlap(a,n)) is not None and d.max()<=.035 for _,n in near):
                    self.reseed_reason='CONTRADICTORY_NEAR'
                else:
                    if self.reseed_reason=='COMMON_PREFIX':
                        # A central candidate compatible with the previous
                        # anchor must agree through the steering region.
                        conflicts=False
                        for _,n in near:
                            if abs(n[0,1]-previous_anchor)>.09:continue
                            d=overlap(a,n)
                            if d is None or d.max()>.035:conflicts=True;break
                        if conflicts:
                            self.reseed_reason='CONTRADICTORY_NEAR'
                        else:near_in=[p];wide_in=[matched];chosen=(p,a);reseeded=True
                    else:near_in=[p];wide_in=[matched];chosen=(p,a);reseeded=True
        # R8 only: when the regular recovery fails, independently verify the
        # visible Y using pre-component-filter masks in both BEV scales.
        # After a long stop the old anchor is a search hint, not a path.
        recent_raw=self.raw_last is not None and 0<stamp-self.raw_last<=150_000_000
        recent_tracking=self.last_tracking is not None and 0<stamp-self.last_tracking<=500_000_000
        if self.raw_merge and not reseeded and fresh and boundary_visible and raw_observations is not None and previous_anchor is not None and (self.v<=.30 or recent_tracking or recent_raw) and command(near_in,BASE_SPEED)[2] in ('CENTRAL_PATH_UNCERTAIN','LOOKAHEAD_NOT_OBSERVED'):
            from merge_raw_recovery import raw_merge_candidate
            self.raw_attempts+=1
            result,self.reseed_reason=raw_merge_candidate(*raw_observations,previous_anchor,self.previous_k,allow_joined=self.v<=.30 or (recent_raw and (self.v<=.45+1e-9 or recent_preview) and self.raw_streak>=3))
            if result is not None:
                p,a,cap=result
                conflict=False
                for _,b in near+arrays(wide):
                    if abs(b[0,1]-previous_anchor)>.09:continue
                    d=overlap(a,b)
                    if d is None or d.max()>.055:conflict=True;break
                if conflict:
                    self.raw_streak=0;self.raw_previous=None;self.reseed_reason='RAW_PATH_CONFLICT'
                else:
                    d=overlap(a,self.raw_previous) if self.raw_previous is not None else None
                    self.raw_streak=self.raw_streak+1 if d is not None and d.max()<=.025 else 1
                    self.raw_previous=a
                    if self.raw_streak>=3:
                        near_in=[p];wide_in=[];near_only_cap=cap;reseeded=True;raw_accepted=True
                    else:self.reseed_reason='RAW_CONFIRMING'
            else:self.raw_streak=0;self.raw_previous=None
        else:self.raw_streak=0;self.raw_previous=None
        self.preview_cap=None
        candidate=None;preview_a=None;preview_limit=None
        if self.merge_preview and fresh and boundary_visible and reseeded and self.reseed_reason!='COMMON_PREFIX':
            prior=arrays(near_in)
            if len(prior)==1:
                preview_a=prior[0][1]
                if raw_accepted:
                    from merge_raw_recovery import raw_merge_preview
                    candidate=raw_merge_preview(preview_a,raw_observations[1],previous_anchor)
                elif near_only_cap is None and len(wide_in)==1:
                    candidate=wide_in[0]
                if candidate is not None:
                    preview_limit=confirmed_merge_preview(preview_a,candidate,wide,previous_anchor,self.previous_k)
        if preview_limit is not None:
            d=overlap(preview_a,self.preview_previous) if self.preview_previous is not None else None
            self.preview_streak=self.preview_streak+1 if d is not None and d.max()<=.025 else 1
            self.preview_previous=preview_a
            if self.preview_streak>=3:
                self.preview_cap=preview_limit
                wide_in=[candidate]
        else:self.preview_streak=0;self.preview_previous=None;self.preview_last=None
        if getattr(self.base,'refine',0) in (10,11,12):
            self.base.allow_straight_boost=bool(fresh and boundary_visible and not reseeded and len(near)==1 and self.reason=='BASE')
        v,w,state=self.base.update(near_in,speed,wide_in,stamp)
        if state=='TRACKING' and v>0:
            self.anchor=self.base.anchor
            if not reseeded:self.last_tracking=stamp
            if reseeded:
                # A reconstructed path is not normal tracking: retain modest
                # speed, original acceleration and the independent yellow guard.
                common=self.reseed_reason=='COMMON_PREFIX'
                recovery_limit=near_only_cap if near_only_cap is not None else 1.10
                promoted=self.preview_cap is not None and getattr(self.base,'preview_m',0.)>=1.40
                if promoted:recovery_limit=self.preview_cap
                cap=min(v,recovery_limit);w=w*cap/v;v=cap
                self.reseed_frames+=1;self.reason='MERGE_COMMON_PREFIX' if common else 'MERGE_RESEEDED'
                if common:self.common_frames+=1
                if near_only_cap is not None:
                    if raw_accepted:
                        self.reason='MERGE_RAW_JOINED' if self.reseed_reason=='RAW_JOINED_PREFIX_CONFIRMED' else 'MERGE_RAW_Y';self.raw_frames+=1;self.raw_joined_frames+=int(self.reason=='MERGE_RAW_JOINED');self.raw_last=stamp
                    else:self.reason='MERGE_NEAR_ONLY';self.near_only_frames+=1
                if promoted:
                    self.preview_last=stamp;self.preview_frames+=1;self.preview_raw_frames+=int(raw_accepted)
                    self.reason='MERGE_RAW_PREVIEW' if raw_accepted else 'MERGE_PREVIEW_CONFIRMED'
                else:self.preview_last=None
            # Preserve normal Stage71 unless a branch was disambiguated.
            if self.reason=='BRANCH_CONTINUITY':
                # No increase if the current yellow observation is absent.
                limit=1.67 if self.enhanced and boundary_visible else 1.25
                if self.merge_fast and fresh and chosen is not None and matched is not None:
                    aa=chosen[1];bb=arrays([matched])
                    # R5 also permits a genuinely common prefix of multiple
                    # branches; divergent alternatives keep the old cap.
                    common=len(near)==1 or (self.reseed and all(n is aa or ((d:=overlap(aa,n)) is not None and d.max()<=.020) for _,n in near))
                    if common and bb and strong_branch_prefix(aa,bb[0][1],previous_anchor,w/v,self.base.preview_m,boundary_visible):
                        limit=1.95
                        if v>1.67:self.fast_branch_frames+=1
                cap=min(v,limit);w=w*cap/v;v=cap
            # Slow ahead of a strong curve, including an approach to a taper.
            if self.base.tight_preview:
                tight_cap=1.10
                # Only a normal, independently matched near/wide guide may
                # approach a still-distant tight bend at the higher cap.
                # The original plan's braking limit remains authoritative.
                if getattr(self.base,'speed6',False) and fresh and boundary_visible and not reseeded and len(near)==1 and self.reason=='BASE' and getattr(self.base,'preview_m',0.)>=1.5 and self.base.monitor_near is not None and self.base.monitor_wide is not None:
                    from moving_camera_control import curve_limits
                    bends=curve_limits(self.base.monitor_near)+curve_limits(self.base.monitor_wide)
                    tight=[d for d,k in bends if abs(k)>=1.2]
                    if tight and min(tight)>.35:tight_cap=1.25
                cap=min(v,tight_cap);w=w*cap/v;v=cap;self.guarded+=1
        elif fresh and self.anchor is not None and state in ('CENTRAL_PATH_UNCERTAIN','LOOKAHEAD_NOT_OBSERVED'):
            pool=[]
            for p,a in arrays(wide):
                if a[0,0]>.45 or abs(a[0,1]-self.anchor)>.08:continue
                vv,ww,ss=command([p],BASE_SPEED)
                if ss!='TRACKING' or abs(ww/vv-self.previous_k)>.65:continue
                corroborated=any((d:=overlap(n,a)) is not None and d.max()<=.055 for _,n in near)
                if near and not corroborated:continue
                pool.append((p,a,vv,ww,corroborated))
            if len(pool)==1:
                p,a,vv,ww,confirmed=pool[0]
                raster=False
                # A single current wide candidate already passed the original
                # anchor, curvature and uniqueness tests. Do not override a
                # contradictory near path, stale tracking or missing boundary.
                if self.merge_fast and not confirmed and not near and boundary_visible and self.last_tracking is not None and 0<stamp-self.last_tracking<=500_000_000:
                    raster=raster_corroborates(a,near_observation)
                    if raster:self.raster_streak=previous_streak+1
                qualified=raster and self.raster_streak>=3
                limit=(1.50 if self.enhanced and boundary_visible else 1.10) if confirmed else (1.10 if qualified else .30)
                cap,known,_,_=plan(a,[p],ww/vv,max_speed=limit)
                if known and cap>0:
                    v=min(cap,speed,self.v+ACCEL*dt);w=ww/vv*v
                    if v>0:
                        state='RECOVERING_WIDE';self.recovered+=1
                        self.base.monitor_near=None;self.base.monitor_wide=a
                        self.reason='BRANCH_WIDE_CONFIRMED' if confirmed else ('WIDE_RASTER_CONFIRMED' if qualified else 'WIDE_CRAWL')
                        if qualified:self.raster_confirmed_frames+=1
        if self.merge_priority and state=='TRACKING' and v>0 and fresh and boundary_visible:
            # The previous blanket recovery promotion regressed sampled
            # clearance. Restore a modest nominal pace; offer a bounded
            # higher candidate only on a CURRENT observed merge.
            promoted=self.reason in ('MERGE_RAW_PREVIEW','MERGE_PREVIEW_CONFIRMED')
            if not self.base.tight_preview and abs(w/v)<=.25 and getattr(self.base,'preview_m',0.)>=1.40 and self.base.monitor_wide is not None:
                distance=observed_merge_distance(self.base.monitor_wide,wide)
                if raw_accepted and self.reseed_reason=='RAW_Y_CONFIRMED':
                    raw_distance=near_in[0].get('merge_x_m')
                    if raw_distance is not None:distance=raw_distance if distance is None else min(distance,raw_distance)
                if distance is not None and .35<=distance<=1.80:
                    self.merge_distance=distance;self.priority_k=w/v
                    self.priority_v=min(v,1.95)
                    self.priority_limit=min(1.95,getattr(self.base,'speed_limit_mps',v),self.preview_cap if promoted and self.preview_cap is not None else 1.95)
            if promoted or self.merge_distance is not None:
                cap=min(v,1.50);w=w*cap/v;v=cap
        if state!='TRACKING' or v<=0 or not boundary_visible:
            self.preview_last=None;self.preview_streak=0;self.preview_previous=None;self.preview_cap=None
        self.v=v;self.base.speed=v
        if v>0:self.previous_k=w/v
        self.base.mode_reason=self.reason if self.reason!='BASE' else self.base.mode_reason
        return v,w,state
