import math,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from stage60_camera_control import command,MAX_SPEED as BASE_SPEED
from stage67_camera_control import Stage67Controller,MAX_SPEED
from stage68_camera_control import Stage68Controller,straight_fit

def stripe(offset=0.,heading=0.,end=.95,noise=0.):
    x=np.arange(.28,end,.025);y=offset+math.tan(heading)*(x+.1285)+noise*np.sin(np.arange(len(x))*2.3)
    return dict(points_xy_m=np.column_stack((x,y)).tolist(),length_m=end-.28)
def arc(r,sign=1):
    t=np.linspace(.65,1.5,80);x=r*np.sin(t)-.1285;y=sign*r*(1-np.cos(t))
    return dict(points_xy_m=np.column_stack((x,y)).tolist(),length_m=r*(t[-1]-t[0]))
def run():
    c=Stage68Controller()
    for i in range(160):
        v,w,s=c.update([stripe(noise=.002)],MAX_SPEED,[stripe(end=2.9,noise=.002)],i*30_000_000)
        assert s=='TRACKING' and abs(w)<.03
    assert v==MAX_SPEED and c.mode=='STRAIGHT_STABILIZED'
    v,w,s=c.update([stripe(.045)],MAX_SPEED,[stripe(.045,end=2.9)],4_800_000_000)
    assert 0<v<=8/3.6
    for j,r in enumerate((.5,.95,1.4)):
        p=arc(r);rv,rw,rs=command([p],BASE_SPEED)
        v,w,s=c.update([p],MAX_SPEED,[p],4_830_000_000+j*30_000_000)
        assert s==rs and c.lookahead_m==.55
        if rv:assert abs(w/v-rw/rv)<1e-12
    assert c.update([],MAX_SPEED,[],5_000_000_000)[:2]==(0.,0.)
    for sign in (-1,1):
        c=Stage68Controller();y=sign*.065;psi=sign*.05;delta=0.;dt=.03;errors=[];history=[(y,psi)]*4
        for i in range(500):
            yy,pp=history.pop(0);history.append((y,psi))
            off=-yy/math.cos(pp);heading=-pp
            v,w,s=c.update([stripe(off,heading,noise=.002)],MAX_SPEED,[stripe(off,heading,2.9,.002)],i*30_000_000)
            assert s=='TRACKING',(i,y,psi,s)
            demand=math.atan(.257*w/v) if v else 0.
            delta+=max(-1.5*dt,min(1.5*dt,(demand-delta)*dt/.12))
            y+=v*math.sin(psi)*dt;psi+=v*math.tan(delta)/.257*dt;errors.append(y)
        assert max(map(abs,errors[-100:]))<.01,(sign,errors[-1])
        print('synthetic delayed bicycle sign',sign,'max',max(map(abs,errors)),'tail',max(map(abs,errors[-100:])))
    print('Stage68 straight stabilization, speed guard and unchanged curve steering PASS')
if __name__=='__main__':run()
