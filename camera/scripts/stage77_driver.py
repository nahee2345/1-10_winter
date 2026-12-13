"""Experimental corner/merge fallback around Stage75. Current images only."""
import numpy as np
from stage75_driver import Stage75Driver
from moving_camera_control import candidates,matched_wide
from stage77_curve import choose_arc
from yellow_envelope_control import clearance
from stage67_camera_control import curve_speed,ACCEL

class Stage77Driver(Stage75Driver):
    def __init__(self,branch,guard):
        super().__init__(branch,guard)
        self.arc_frames=0;self.short_frames=0;self.arc_failed=0
        self.arc_horizon=None;self.arc_error=None
    def update(self,paths,speed,wide,stamp,yellow,boundary_visible):
        previous=self.v;previous_k=self.branch.previous_k
        dt=.03 if self.stamp is None else max(0.,min(.15,(stamp-self.stamp)/1e9))
        self.arc_horizon=None;self.arc_error=None
        v,w,state=super().update(paths,speed,wide,stamp,yellow,boundary_visible)
        d=self.guard.clearance
        # Do not run extra geometry on normal, well-cleared paths.
        if v>0 and d is not None and d>=.045:return v,w,state
        if not boundary_visible or len(yellow)<8:return v,w,state
        # Prefer the selected near/wide pair. Without one require a unique
        # current near stripe; never choose an ambiguous alternative blindly.
        pair=self.branch.current_pair
        if pair is not None:a=pair[0]
        else:
            pool=[a for a in candidates(paths) if abs(a[0,1])<=.20]
            if len(pool)!=1:return v,w,state
            a=pool[0]
            if v<=0 and matched_wide(a,wide) is None:return v,w,state
        base_k=w/v if v>0 else previous_k
        r=choose_arc(a,yellow,clearance,base_k,previous_k)
        if r is None:
            self.arc_failed+=1
            # Only the existing positively checked command may survive.
            return v,w,state
        k,margin,cap,horizon,error=r
        # Retain the old speed limit when moving, except where the old
        # controller has no command. Recovery from stop is capped at crawl.
        if v>0:cap=min(cap,v)
        else:cap=min(cap,.35)
        if abs(k)>=.35:cap=min(cap,curve_speed(k))
        if self.branch.base.tight_preview:cap=min(cap,1.10)
        v=min(cap,speed,previous+ACCEL*dt)
        if v<=0:return 0.,0.,state
        self.arc_frames+=1
        if horizon<.55:self.short_frames+=1
        self.arc_horizon=horizon;self.arc_error=error
        self.guard.clearance=margin;self.guard.reason='OBSERVED_CURVE_ARC'
        self.branch.base.mode_reason='OBSERVED_CURVE_ARC'
        self.branch.anchor=float(a[0,1])
        return self.finish(v,v*k,'TRACKING' if horizon>=.55 else 'RECOVERING_WIDE')
    def evidence(self):
        return dict(super().evidence(),curve_arc_frames=self.arc_frames,
                    curve_short_frames=self.short_frames,curve_arc_rejected_frames=self.arc_failed)
