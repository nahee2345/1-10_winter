"""Candidate rear-wheel + measured steering odometry. No world pose input."""
import math

def curvature(left,right,L=.257,T=.162):
    if not all(map(math.isfinite,(left,right))) or max(abs(left),abs(right))>.65:
        raise ValueError('invalid steering angle')
    a,b=math.tan(left),math.tan(right)
    return .5*(a/(L+T*a/2)+b/(L-T*b/2))

class SteeringOdometry:
    def __init__(self,weight=1.,radius=.0335,track=.162):
        if not 0<=weight<=1:raise ValueError('invalid weight')
        self.weight=weight;self.radius=radius;self.track=track
        self.x=self.y=self.yaw=self.unwrapped_yaw=0.
        self.last=None
    def step(self,t,left,right,steer_left,steer_right):
        if not all(map(math.isfinite,(t,left,right,steer_left,steer_right))):return None
        try:k=curvature(steer_left,steer_right,T=self.track)
        except ValueError:return None
        old=self.last
        if old is not None and t<=old[0]:return None
        self.last=(t,left,right,k)
        if old is None:return None
        dt=t-old[0]
        if dt>1:return None
        dl=self.radius*(left-old[1]);dr=self.radius*(right-old[2])
        ds=(dl+dr)/2
        wheel=(dr-dl)/self.track
        steering=ds*(k+old[3])/2
        dyaw=(1-self.weight)*wheel+self.weight*steering
        if abs(dyaw)<1e-9:
            self.x+=ds*math.cos(self.yaw);self.y+=ds*math.sin(self.yaw)
        else:
            self.x+=ds/dyaw*(math.sin(self.yaw+dyaw)-math.sin(self.yaw))
            self.y+=ds/dyaw*(math.cos(self.yaw)-math.cos(self.yaw+dyaw))
        self.yaw=math.remainder(self.yaw+dyaw,2*math.pi)
        self.unwrapped_yaw+=dyaw
        return self.x,self.y,self.yaw,ds/dt,dyaw/dt

if __name__=='__main__':
    for k in (-1.5,0.,1.5):
        a=math.atan2(.257*k,1-.162*k/2)
        b=math.atan2(.257*k,1+.162*k/2)
        assert math.isclose(curvature(a,b),k,abs_tol=1e-12)
        for weight in (0.,.5,1.):
            for ds in (-.1,.1):
                m=SteeringOdometry(weight)
                assert m.step(0,0,0,a,b) is None
                out=m.step(.5,ds*(1-.162*k/2)/.0335,ds*(1+.162*k/2)/.0335,a,b)
                assert math.isclose(out[2],ds*k,abs_tol=1e-12)
                assert math.isclose(out[3],ds/.5,abs_tol=1e-12)
                assert m.step(.5,0,0,a,b) is None
    print('Steering odometry analytic left/right/straight and reverse checks PASS')
