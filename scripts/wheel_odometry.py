"""Wheel-only rear-axle odometry, with no world pose or evaluation data."""
import math
class WheelOdometry:
    def __init__(self,radius=.0335,track=.162):
        self.radius=radius;self.track=track
        self.x=self.y=self.yaw=0.;self.last=None
    def step(self,t,left,right):
        if not all(map(math.isfinite,(t,left,right))):return None
        old=self.last
        if old is not None and t==old[0]:return None
        self.last=(t,left,right)
        if old is None or t<old[0]:return None
        dt=t-old[0]
        if dt>1:return None
        dl=self.radius*(left-old[1]);dr=self.radius*(right-old[2])
        ds=(dl+dr)/2;dyaw=(dr-dl)/self.track
        if abs(dyaw)<1e-9:
            self.x+=ds*math.cos(self.yaw);self.y+=ds*math.sin(self.yaw)
        else:
            self.x+=ds/dyaw*(math.sin(self.yaw+dyaw)-math.sin(self.yaw))
            self.y+=ds/dyaw*(math.cos(self.yaw)-math.cos(self.yaw+dyaw))
        self.yaw=math.remainder(self.yaw+dyaw,2*math.pi)
        return self.x,self.y,self.yaw,ds/dt,dyaw/dt
if __name__=='__main__':
    o=WheelOdometry()
    assert o.step(0,0,0) is None
    assert math.isclose(o.step(.5,1,1)[0],.0335)
    assert o.step(.5,1,1) is None
    assert o.step(1,0,0)[3]<0
    a=o.step(1.5,0,1)
    assert a[4]>0 and a[2]>0
    assert o.step(0,0,0) is None
    print('Wheel odometry: 6 assertions PASS')
