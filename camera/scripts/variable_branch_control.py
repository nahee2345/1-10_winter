"""Opt-in camera-only branch continuity, conservative preview and recovery."""
import math
import numpy as np
from stage60_camera_control import command,MAX_SPEED as BASE_SPEED
from moving_camera_control import candidates,matched_wide
from stage67_camera_control import plan,ACCEL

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

class BranchControl:
    def __init__(self,base,enhanced=False):
        self.base=base;self.enhanced=enhanced;self.anchor=None;self.previous_k=0.;self.v=0.;self.stamp=None
        self.selected=0;self.recovered=0;self.guarded=0
        self.reason='BASE';self.current_pair=None
    def update(self,paths,speed,wide,stamp,boundary_visible=False):
        dt=.03 if self.stamp is None else max(0.,min(.15,(stamp-self.stamp)/1e9))
        fresh=self.stamp is not None and 0<stamp-self.stamp<=150_000_000
        self.stamp=stamp;self.reason='BASE';self.current_pair=None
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
        v,w,state=self.base.update(near_in,speed,wide_in,stamp)
        cache=getattr(self.base,'observed_plan',None)
        if state=='TRACKING' and cache is not None and cache[1] is not None:
            self.current_pair=(self.base.selected_near,cache[1])
        if state=='TRACKING' and v>0:
            self.anchor=self.base.anchor
            # Preserve normal Stage71 unless a branch was disambiguated.
            if self.reason=='BRANCH_CONTINUITY':
                # No increase if the current yellow observation is absent.
                cap=min(v,1.67 if self.enhanced and boundary_visible else 1.25);w=w*cap/v;v=cap
            # Slow ahead of a strong curve, including an approach to a taper.
            if self.base.tight_preview:
                cap=min(v,1.10);w=w*cap/v;v=cap;self.guarded+=1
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
                limit=(1.50 if self.enhanced and boundary_visible else 1.10) if confirmed else .30
                cap,known,_,_=plan(a,[p],ww/vv,max_speed=limit)
                if known and cap>0:
                    v=min(cap,speed,self.v+ACCEL*dt);w=ww/vv*v
                    if v>0:state='RECOVERING_WIDE';self.recovered+=1;self.reason='BRANCH_WIDE_CONFIRMED' if confirmed else 'WIDE_CRAWL'
        self.v=v;self.base.speed=v
        if v>0:self.previous_k=w/v
        self.base.mode_reason=self.reason if self.reason!='BASE' else self.base.mode_reason
        return v,w,state
