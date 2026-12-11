import math,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from accuracy_camera_control import AccuracyController,STRAIGHT_SPEED,CORNER_SPEED,RECOVERY_SPEED,L

def stripe(offset=0.,heading=0.,end=.95,noise=0.):
    x=np.arange(.28,end,.025)
    y=offset+np.tan(heading)*(x+.1285)+noise*np.sin(np.arange(len(x))*2.3)
    return dict(points_xy_m=np.column_stack((x,y)).tolist(),length_m=float(end-.28))

def run():
    c=AccuracyController()
    for i in range(100):
        v,w,state=c.update([stripe(noise=.002)],STRAIGHT_SPEED,[stripe(end=2.9,noise=.002)],i*30_000_000)
        assert state=='TRACKING' and abs(w)<.025
    assert c.mode=='STRAIGHT' and abs(v-STRAIGHT_SPEED)<1e-9
    assert AccuracyController().update([],STRAIGHT_SPEED,[],0)[0]==0
    assert AccuracyController().update([stripe(.04),stripe(-.04)],STRAIGHT_SPEED,[],0)[0]==0
    c=AccuracyController();c.update([stripe()],STRAIGHT_SPEED,[stripe(end=2.9)],0)
    for i in range(1,6):
        v,w,state=c.update([],STRAIGHT_SPEED,[stripe(end=2.9)],i*30_000_000)
        assert 0<v<=RECOVERY_SPEED and state=='RECOVERING_WIDE'
    assert c.update([],STRAIGHT_SPEED,[stripe(end=2.9)],180_000_000)[0]==0
    c=AccuracyController();c.update([stripe()],STRAIGHT_SPEED,[stripe(end=2.9)],0)
    assert c.update([stripe(.45)],STRAIGHT_SPEED,[stripe(end=2.9)],30_000_000)[2]=='RECOVERING_WIDE'
    # Straight closed-loop bicycle test, including finite servo lag and noise.
    for sign in (-1,1):
        c=AccuracyController();y=sign*.08;psi=sign*.06;delta=0.;dt=.03;errors=[]
        for i in range(400):
            heading=-psi;offset=-y/max(math.cos(psi),.1)
            v,w,state=c.update([stripe(offset,heading,noise=.002)],STRAIGHT_SPEED,[stripe(offset,heading,2.9,.002)],i*30_000_000)
            assert state=='TRACKING',(i,y,psi,state)
            demand=math.atan(L*w/v) if v else 0.
            delta+=max(-1.5*dt,min(1.5*dt,(demand-delta)*dt/.12))
            y+=v*math.sin(psi)*dt;psi+=v*math.tan(delta)/L*dt
            errors.append(y)
        assert max(map(abs,errors))<.13 and max(map(abs,errors[-100:]))<.01,(max(map(abs,errors)),errors[-1])
    print('accuracy camera synthetic tracking and recovery PASS')
if __name__=='__main__':run()
