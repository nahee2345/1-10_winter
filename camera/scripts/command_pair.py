"""Pair same-image ROS speed and steering; independent of ROS and Gazebo."""
import math
AGE_NS=150_000_000
FUTURE_NS=5_000_000
FRAME='rear_axle'
WHEELBASE=.257
MAX_SPEED=11./3.6
MAX_STEER=math.radians(28.)

def fresh(stamp,now):
    return stamp>0 and now>0 and -FUTURE_NS<=now-stamp<=AGE_NS

class PairGate:
    def __init__(self,max_speed=MAX_SPEED):
        if not math.isfinite(max_speed) or not 0<max_speed<=15./3.6:raise ValueError('invalid speed cap')
        self.max_speed=max_speed
        self.pending={};self.last_stamp=0;self.active=None
    def stop(self,now):
        self.pending.clear();self.active=None
        self.last_stamp=max(self.last_stamp,now)
    def receive(self,kind,stamp,frame,value,wall,now):
        if stamp<=self.last_stamp:return None,'REPLAY'
        limit=self.max_speed if kind=='speed' else MAX_STEER
        if kind not in ('speed','steering') or frame!=FRAME or not fresh(stamp,now) or not math.isfinite(value) or abs(value)>limit+1e-9 or (kind=='speed' and value<0):
            self.stop(now);return (0.,0.),'INVALID'
        previous=self.pending.get(kind)
        if previous is not None and stamp<=previous[0]:return None,'REPLAY'
        self.pending[kind]=(stamp,value,wall)
        self.prune(wall,now)
        if len(self.pending)!=2:return None,'WAIT_PAIR'
        a,b=self.pending['speed'],self.pending['steering']
        if a[0]!=b[0]:
            del self.pending['speed' if a[0]<b[0] else 'steering']
            return None,'MISMATCH'
        self.pending.clear();self.last_stamp=stamp
        self.active=(stamp,min(a[2],b[2]))
        return (a[1],a[1]*math.tan(b[1])/WHEELBASE),'ACCEPTED'
    def prune(self,wall,now):
        self.pending={k:v for k,v in self.pending.items() if 0<=wall-v[2]<=AGE_NS and fresh(v[0],now)}
    def tick(self,wall,now):
        self.prune(wall,now)
        if self.active is None:return False
        stamp,received=self.active
        if not fresh(stamp,now) or not 0<=wall-received<=AGE_NS:
            self.active=None;return False
        return True
