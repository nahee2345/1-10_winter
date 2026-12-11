import math,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from stage70_camera_control import Stage70Controller,MAX_SPEED,STEER_RATE,FALLBACK
from stage60_camera_control import command,MAX_SPEED as BASE_SPEED
from stage67_camera_control import ACCEL
from test_stage68_camera_control import stripe,arc

def run():
    assert ACCEL==1.5
    c=Stage70Controller();a=[stripe()];wide=[stripe(end=3.45)]
    for i in range(180):
        v,w,s=c.update(a,MAX_SPEED,wide,i*30_000_000)
        assert s=='TRACKING' and abs(w)<1e-9
    assert v==MAX_SPEED and abs(c.lookahead_m-1.5)<1e-9
    # Minor threshold crossing retains normal speed instead of an 8km/h reset.
    v,w,s=c.update([stripe(.028)],MAX_SPEED,[stripe(.028,end=3.45)],5_400_000_000)
    assert c.normal and v>FALLBACK and not c.fast
    v,w,s=c.update(a,MAX_SPEED,[],5_430_000_000)
    assert s=='TRACKING' and c.mode=='STRAIGHT_HOLD' and v<=FALLBACK
    assert c.lookahead_m>.55
    for i in range(1,5):c.update(a,MAX_SPEED,[],5_430_000_000+i*30_000_000)
    assert c.lookahead_m==.55 and not c.straight
    # Positive/negative curve commands: no straight slew limiter on a real bend.
    for r in (.50,.95,1.40):
        for sign in (-1,1):
            c=Stage70Controller()
            for i in range(6):c.update(a,MAX_SPEED,wide,i*30_000_000)
            p=arc(r,sign);rv,rw,rs=command([p],BASE_SPEED)
            v,w,s=c.update([p],MAX_SPEED,[p],180_000_000)
            assert s==rs and c.lookahead_m==.55
            if v:assert abs(w/v-rw/rv)<1e-12
    assert c.update([],MAX_SPEED,[],210_000_000)[:2]==(0.,0.)
    # Delayed straight kinematic model with repeated one-frame wide dropout.
    for sign in (-1,1):
        c=Stage70Controller();y=sign*.065;psi=sign*.05;delta=0.;dt=.03;errors=[];history=[(y,psi)]*4
        for i in range(500):
            yy,pp=history.pop(0);history.append((y,psi));off=-yy/math.cos(pp)
            near=[stripe(off,-pp,noise=.002)]
            wide=[] if i%53==40 else [stripe(off,-pp,3.45,.002)]
            v,w,s=c.update(near,MAX_SPEED,wide,i*30_000_000)
            assert s=='TRACKING',(i,y,psi,s)
            demand=math.atan(.257*w/v) if v else 0.
            delta+=max(-1.5*dt,min(1.5*dt,(demand-delta)*dt/.12))
            y+=v*math.sin(psi)*dt;psi+=v*math.tan(delta)/.257*dt;errors.append(y)
        tail=max(map(abs,errors[-100:]));assert tail<.01,(sign,tail)
        print('delayed straight',sign,'max',max(map(abs,errors)),'tail',tail)
    print('Stage70 straight hold, expiry, bend fallback, acceleration and 11km/h PASS')
if __name__=='__main__':run()
