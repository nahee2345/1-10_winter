"""Provisional brushed DC motor model; not measured TT-02 motor data."""
from dataclasses import dataclass
import math
@dataclass(frozen=True)
class Motor:
    voltage:float=7.2
    resistance:float=.25
    kt:float=.004
    ke:float=.004
    current_limit:float=20.
    def evaluate(self,duty,omega):
        assert math.isfinite(duty) and math.isfinite(omega)
        duty=max(-1.,min(1.,duty))
        current=max(-self.current_limit,min(self.current_limit,(duty*self.voltage-self.ke*omega)/self.resistance))
        return current,self.kt*current
if __name__=='__main__':
    m=Motor()
    assert m.evaluate(0,0)==(0,0)
    assert m.evaluate(1,0)==(20,.08)
    assert m.evaluate(-1,0)==(-20,-.08)
    assert abs(m.evaluate(1,1800)[1])<1e-12
    assert m.evaluate(1,2000)[1]<0
    assert m.evaluate(.5,100)[1]<m.evaluate(.5,0)[1]
    print('Motor reference: 6 assertions PASS')
