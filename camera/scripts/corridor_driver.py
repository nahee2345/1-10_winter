"""Opt-in integration with the previous branch controller and boundary fallback."""
import math
import numpy as np
from corridor_control import plan_corridor,steering,ACCEL
from yellow_envelope_control import clearance
from stage67_camera_control import curve_speed

class CorridorDriver:
    def __init__(self,branch,guard):
        self.branch=branch;self.guard=guard;self.offset=0.;self.used=0;self.fallback=0
        self.stamp=None;self.v=0.;self.clearance=None;self.cap=None;self.support=None
    def update(self,paths,speed,wide,stamp,yellow,boundary_visible):
        dt=.03 if self.stamp is None else max(0.,min(.15,(stamp-self.stamp)/1e9))
        self.stamp=stamp;self.clearance=None;self.cap=None;self.support=None
        v,w,state=self.branch.update(paths,min(speed,11/3.6),wide,stamp,boundary_visible)
        pair=self.branch.current_pair
        p=None
        if state=='TRACKING' and v>0 and pair is not None and boundary_visible:
            p=plan_corridor(*pair,yellow,self.offset)
        if p is not None:
            cap=min(speed,p[4])
            # Preserve existing tight-preview restriction.
            if self.branch.base.tight_preview:cap=min(cap,1.10)
            k=steering(p,self.v)
            if abs(k)>=.35:cap=min(cap,curve_speed(k))
            # Verify initial commanded arc, not only the nominal selected path.
            immediate=clearance(yellow,k,.30)
            if immediate>=.025:
                self.offset=p[2];self.clearance=min(p[3],immediate);self.cap=cap;self.support=p[5]
                v=min(cap,self.v+ACCEL*dt);w=v*k
                self.used+=1;self.branch.base.mode_reason='INTEGRATED_CORRIDOR'
                self.guard.clearance=self.clearance;self.guard.reason='CORRIDOR_CLEAR'
                return self.finish(v,w,state)
        self.fallback+=1;self.offset=0.
        v,w,state=self.guard.apply(v,w,state,yellow)
        if self.guard.reason!='YELLOW_CLEAR':self.branch.base.mode_reason=self.guard.reason
        return self.finish(v,w,state)
    def finish(self,v,w,state):
        self.v=v;self.branch.v=v;self.branch.base.speed=v
        if v>0:
            self.branch.previous_k=w/v
            self.branch.base.delta=math.atan(.257*w/v)
        return v,w,state
    def reset(self):
        self.v=0.;self.stamp=None;self.offset=0.
    def evidence(self):
        return dict(corridor_frames=self.used,corridor_fallback_frames=self.fallback)
