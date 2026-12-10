"""Provisional ideal open differential reference, not a Gazebo actuator."""
import math
from dataclasses import dataclass
@dataclass(frozen=True)
class Drivetrain:
    ratio: float=8.27
    radius: float=.0335
    efficiency: float=.85
    def axle(self,carrier_speed,delta,axle_torque):
        return (carrier_speed-delta,carrier_speed+delta,axle_torque/2,axle_torque/2)
    def evaluate(self,motor_rad_s,motor_nm,front_delta=0.,rear_delta=0.):
        carrier=motor_rad_s/self.ratio
        torque=motor_nm*self.ratio*self.efficiency/2
        return self.axle(carrier,front_delta,torque),self.axle(carrier,rear_delta,torque)
if __name__=='__main__':
    d=Drivetrain()
    for speed in (-100.,0.,100.):
        for delta in (-2.,0.,2.):
            f,r=d.evaluate(speed,.1,delta,-delta)
            for a in (f,r):
                assert math.isclose((a[0]+a[1])/2,speed/d.ratio,abs_tol=1e-12)
                assert math.isclose(a[2],a[3])
            assert math.isclose(sum(f[2:]+r[2:]),.1*d.ratio*d.efficiency)
    print('Ideal differential reference: 9 cases PASS')
