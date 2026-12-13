"""Stage75: reuse Stage71 steering; corridor correction only when necessary."""
import math
import numpy as np
from corridor_control import plan_corridor,steering,ACCEL
from yellow_envelope_control import clearance
from stage67_camera_control import plan,curve_speed
from stage75_geometry import reacquire

class Stage75Driver:
    def __init__(self,branch,guard):
        self.branch=branch;self.guard=guard;self.v=0.;self.stamp=None
        self.offset=0.;self.used=0;self.fallback=0;self.reacquired=0;self.fast_frames=0
        self.lost_since=None;self.fast_s=0.;self.preview=None
    def update(self,paths,speed,wide,stamp,yellow,boundary_visible):
        dt=.03 if self.stamp is None else max(0.,min(.15,(stamp-self.stamp)/1e9))
        self.stamp=stamp;self.preview=None
        base=self.branch.base
        v,w,state=self.branch.update(paths,min(speed,11/3.6),wide,stamp,boundary_visible)
        if state!='TRACKING' or v<=0:
            self.fast_s=0.
            if self.lost_since is None:self.lost_since=stamp
            if state in ('CENTRAL_PATH_UNCERTAIN','LOOKAHEAD_NOT_OBSERVED') and boundary_visible:
                anchor=self.branch.anchor if stamp-self.lost_since<300_000_000 else None
                r=reacquire(paths,wide,yellow,clearance,anchor)
                if r is not None:
                    k,at,_,_,_=r;v=min(.45,self.v+ACCEL*dt);w=v*k;state='RECOVERING_WIDE'
                    self.branch.anchor=at;self.reacquired+=1;base.mode_reason='CURRENT_PAIR_REACQUIRE'
            self.fallback+=1
            return self.finish(*self.guard.apply(v,w,state,yellow))
        self.lost_since=None
        pair=self.branch.current_pair;k=w/v;cache=base.observed_plan
        # Only long, stable, uniquely matched straight observations may exceed
        # the old command ceiling. Retain conservative braking/curvature limits.
        stable=(pair is not None and boundary_visible and base.fast and base.mode=='STRAIGHT_STABILIZED'
                and self.branch.reason=='BASE' and abs(k)<.20 and not base.tight_preview)
        self.fast_s=self.fast_s+dt if stable else 0.
        if stable and self.fast_s>=.35:
            cap,known,_,support=plan(pair[0],[],k,max_speed=speed,cached=cache)
            self.preview=support
            if known:
                v=min(cap,speed,self.v+ACCEL*dt);w=v*k
                if v>11/3.6:self.fast_frames+=1
        initial=None
        if len(yellow)>=8:
            horizon=float(np.clip(.28+.20*v,.40,.80))
            initial=clearance(yellow,k,horizon)
        if pair is not None and boundary_visible and initial is not None and initial<.045:
            p=plan_corridor(*pair,yellow,self.offset)
            # Do not replace normal steering with a second controller for
            # an unshifted path. Only a real clearance-improving offset qualifies.
            if p is not None and abs(p[2])>1e-6:
                q=steering(p,self.v)
                d=clearance(yellow,q,horizon)
                if d>=.035 and d>=initial+.008:
                    self.offset=p[2];self.used+=1
                    cap=min(v,p[4],1.40)
                    if abs(q)>=.35:cap=min(cap,curve_speed(q))
                    v=cap;w=v*q;initial=None;base.mode_reason='CORRIDOR_OFFSET'
        else:self.offset=0.
        if initial is not None and initial>=.025:
            self.guard.clearance=initial;self.guard.reason='YELLOW_CLEAR'
        else:
            self.fallback+=1
            v,w,state=self.guard.apply(v,w,state,yellow,initial_clearance=initial)
        if self.guard.reason!='YELLOW_CLEAR':base.mode_reason=self.guard.reason
        return self.finish(v,w,state)
    def finish(self,v,w,state):
        self.v=v;self.branch.v=v;self.branch.base.speed=v
        if v>0:
            self.branch.previous_k=w/v
            self.branch.base.delta=math.atan(.257*w/v)
        return v,w,state
    def reset(self):
        self.v=0.;self.stamp=None;self.offset=0.;self.fast_s=0.;self.lost_since=None
    def evidence(self):
        return dict(corridor_frames=self.used,corridor_fallback_frames=self.fallback,
                    current_pair_recovery_frames=self.reacquired,long_preview_fast_frames=self.fast_frames)
