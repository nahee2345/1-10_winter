"""Experimental merge-priority speed selection for the ten-car Gazebo trial.
No ground truth, no rear visibility certificate and no actuator authority.
Relative scan velocity and accepted-command speed are provisional proxies.
"""
import math
import numpy as np
from c1_follow_guard import swept_gap,MAX_AGE,BRAKE,REACTION,SAFETY_GAP,STEP,STOP_MARGIN
from c1_core import FRONT_EXTENT,REAR_EXTENT,CAR_WIDTH,CAR_LENGTH
from c1_tracking import Tracker

NORMAL_LIMIT=1.50
FAST_LIMIT=1.95
TIME_MARGIN=.10

def travel(t,initial,target,accel=.9):
    if target<=initial:return target*t
    ramp=(target-initial)/accel
    q=min(t,ramp)
    return initial*q+.5*accel*q*q+target*max(0.,t-q)

def clear_time(distance,initial,target):
    if distance<=0:return 0.
    if target<=0:return math.inf
    lo,hi=0.,2.
    if travel(hi,initial,target)<distance:return math.inf
    for _ in range(24):
        mid=(lo+hi)/2
        if travel(mid,initial,target)>=distance:hi=mid
        else:lo=mid
    return hi

def choose_priority(tracks,stable,scan_stamp,merge_distance,support,previous_speed,fast_limit):
    """Compare conservative occupancy time intervals for visible side traffic.
    Return a preference only; the caller must retain independent safety gates.
    """
    if not (.35<=merge_distance<=1.80 and support>=merge_distance+REAR_EXTENT+.15 and
            .30<=previous_speed<=FAST_LIMIT and .30<=fast_limit<=FAST_LIMIT):
        return 'MERGE_GEOMETRY_OR_HEADROOM'
    ego_distance=merge_distance+REAR_EXTENT+.15
    initial=max(0.,previous_speed-.15)
    normal=clear_time(ego_distance,initial,min(NORMAL_LIMIT,fast_limit)-.10)
    fast=clear_time(ego_distance,initial,fast_limit-.10)
    if not math.isfinite(fast):return 'MERGE_PREVIEW_TOO_SHORT'
    contenders=[]
    for t in tracks:
        if not t.points:continue
        p=np.asarray(t.points,float)
        if not np.isfinite(p).all():return 'MERGE_TRACK_UNCERTAIN'
        x,y=t.center
        if x<-0.70 or x>merge_distance+.30 or abs(y)>1.10:continue
        # A visible central/front or unassociated close return cannot confer precedence.
        if abs(y)<.24 or t.stamp!=scan_stamp or t.id not in stable or t.velocity is None:
            return 'MERGE_TRACK_UNCERTAIN'
        vx,vy=t.velocity
        other_speed=vx+previous_speed
        if not .05<=other_speed<=3.5:return 'MERGE_TRACK_UNCERTAIN'
        # A vehicle on the side approaching the join must be observed moving inward.
        if math.copysign(1.,y)*vy>=-.04:continue
        front=float(p[:,0].max())+CAR_LENGTH
        earliest=max(0.,(merge_distance-.10-front)/(other_speed+.30))
        contenders.append((earliest,t,other_speed,vy))
    if not contenders:return 'MERGE_NO_TRACKED_CONFLICT'
    if all(normal+TIME_MARGIN<eta for eta,*_ in contenders):return 'MERGE_NORMAL_FIRST'
    if not all(fast+TIME_MARGIN<eta for eta,*_ in contenders):return 'MERGE_YIELD_CONFLICT'
    # Before the join, reject possible overlap of padded longitudinal/lateral
    # envelopes; the observed surface is not treated as a complete vehicle.
    for eta,t,other_speed,vy in contenders:
        p=np.asarray(t.points,float);sign=math.copysign(1.,t.center[1])
        for q in np.linspace(0.,fast,32):
            ego=travel(float(q),initial,fast_limit-.10)
            rear=ego-REAR_EXTENT-.10;front=ego+FRONT_EXTENT+.10
            object_left=float(p[:,0].min())-CAR_LENGTH+max(0.,other_speed-.30)*q
            object_right=float(p[:,0].max())+CAR_LENGTH+(other_speed+.30)*q
            lateral=float(np.min(sign*p[:,1]))-CAR_WIDTH/2+sign*vy*q-.08-.12*q
            if object_right>=rear and object_left<=front and lateral<=CAR_WIDTH/2+.10:
                return 'MERGE_YIELD_CONFLICT'
    return 'MERGE_ADVANCE_FIRST'

class MergePriority:
    def __init__(self):
        self.tracker=Tracker();self.tracks=();self.last_velocity={};self.stable=set()
        self.last_scan=None;self.last_speed=None;self.reason='MERGE_IDLE'
        self.advance_frames=0;self.yield_frames=0;self.confirmed_frames=0;self.proposed_speed=None
    def reset(self):
        self.tracker=Tracker();self.tracks=();self.last_velocity={};self.stable=set()
        self.last_scan=None;self.last_speed=None
    def observe(self,guard,age,delta,previous_speed,previous_yaw):
        frame=getattr(guard,'scan_frame',None)
        if (not guard.valid or frame is None or not 0<=age<=.15 or not -.10<=delta<=.15
            or abs(previous_yaw)>.20):
            self.reset();return
        if frame.stamp==self.last_scan:return
        if self.last_scan is not None and (not .04<=frame.stamp-self.last_scan<=.16 or abs(previous_speed-self.last_speed)>.30):
            self.reset()
        self.tracks=self.tracker.update(frame);self.last_scan=frame.stamp;self.last_speed=previous_speed
        self.stable=set()
        velocities={}
        for t in self.tracks:
            if t.stamp!=frame.stamp or t.velocity is None:continue
            velocities[t.id]=t.velocity
            last=self.last_velocity.get(t.id)
            if t.hits>=3 and last is not None and math.hypot(t.velocity[0]-last[0],t.velocity[1]-last[1])<=.40:
                self.stable.add(t.id)
        self.last_velocity=velocities
    def apply(self,v,w,state,guard,age,delta,follow,previous_speed,dt,merge_distance,support,fast_v,fast_limit,k):
        self.reason='MERGE_IDLE';self.proposed_speed=None
        if merge_distance is None or v<=0 or state!='TRACKING' or abs(k)>.25 or not 0<=age<=.15 or not -.10<=delta<=.15:return v,w,state
        if self.last_scan is None or not guard.valid:
            self.reason='MERGE_TRACK_UNCERTAIN';return v,w,state
        self.reason=choose_priority(self.tracks,self.stable,self.last_scan,merge_distance,support,previous_speed,fast_limit)
        if self.reason=='MERGE_ADVANCE_FIRST' and fast_v>v+1e-6:
            # No override of a static/unknown C1 braking conflict, even if the
            # estimated side-car time window is favorable.
            reaction=REACTION+max(age,delta,0.)
            q=max(fast_v,previous_speed)
            horizon=min(6.,max(.5,q*reaction+q*q/(2*BRAKE)+SAFETY_GAP+STOP_MARGIN+STEP+.045))
            if swept_gap(guard.points,k,horizon,follow,lateral_pad=SAFETY_GAP+STEP) is not None:
                self.reason='MERGE_ADVANCE_STATIC_VETO';return v,w,state
            self.advance_frames+=1;self.proposed_speed=fast_v
            return fast_v,fast_v*k,state
        if self.reason=='MERGE_YIELD_CONFLICT':
            self.yield_frames+=1
            cap=min(v,max(0.,previous_speed-.8*max(0.,min(dt,.10))))
            return cap,cap*k,state
        return v,w,state
    def confirm(self,accepted,v):
        if accepted and self.proposed_speed is not None and v>=self.proposed_speed-.01:self.confirmed_frames+=1
    def evidence(self):
        return dict(merge_priority_advance_proposals=self.advance_frames,merge_priority_confirmed_frames=self.confirmed_frames,merge_priority_yield_frames=self.yield_frames,
                    merge_priority_last_reason=self.reason,merge_priority_scope='GAZEBO_ONLY_COMMAND_PROXY_NO_REAR_CERTIFICATION')
