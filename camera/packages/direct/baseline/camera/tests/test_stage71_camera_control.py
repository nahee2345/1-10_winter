"""Current-frame transition and delayed straight regression, no Gazebo."""
import math,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from stage71_camera_control import Stage71Controller,MAX_SPEED,EXIT_BLEND_S
from stage60_camera_control import command,MAX_SPEED as BASE_SPEED,L
from stage67_camera_control import plan,ACCEL
from moving_camera_control import candidates
from test_stage68_camera_control import stripe,arc

def approach(entry,sign=1,y=.012,r=.5):
    x=np.arange(.28,entry,.025);t=np.arange(0.,1.5,.025)
    pts=np.vstack([np.column_stack((x,np.full_like(x,y))),np.column_stack((entry+r*np.sin(t),y+sign*r*(1-np.cos(t))))])
    return dict(points_xy_m=pts.tolist(),length_m=entry-.28+1.475*r)

def run():
    assert ACCEL==1.5
    for sign in (-1,1):
        c=Stage71Controller();a=[stripe(.012*sign)];wide=[stripe(.012*sign,end=3.45)]
        for i in range(180):v,w,s=c.update(a,MAX_SPEED,wide,i*30_000_000)
        assert v==MAX_SPEED and c.blend==1.
        weights=[]
        for j,e in enumerate((1.4,1.25,1.1,1.,.9)):
            p=approach(e,sign,.012*sign);v,w,s=c.update(a,MAX_SPEED,[p],(180+j)*30_000_000)
            assert s=='TRACKING' and c.mode=='CORNER_ENTRY' and v<=8/3.6
            rv,rw,_=command(a,BASE_SPEED)
            assert v<=plan(candidates(a)[0],[p],rw/rv,max_speed=MAX_SPEED)[0]+1e-9
            weights.append(c.blend)
        assert all(0<x<1 for x in weights) and all(x>y for x,y in zip(weights,weights[1:]))
        for j,r in enumerate((.50,.95,1.40)):
            p=arc(r,sign);rv,rw,rs=command([p],BASE_SPEED)
            v,w,s=c.update([p],MAX_SPEED,[p],(185+j)*30_000_000)
            assert s==rs and c.blend==0. and c.lookahead_m==.55
            if v:assert abs(w/v-rw/rv)<1e-12
        # Simulate an abrupt old turn angle: new exit blend uses current commands.
        for j in range(2):c.update(a,MAX_SPEED,wide,(188+j)*30_000_000)
        c.delta=sign*math.radians(28)
        v,w,s=c.update(a,MAX_SPEED,wide,190*30_000_000)
        assert c.mode=='CORNER_EXIT_BLEND' and abs(c.blend-.03/EXIT_BLEND_S)<1e-9
        assert abs(math.atan(L*w/v))<math.radians(2)
        for j in range(191,211):v,w,s=c.update(a,MAX_SPEED,wide,j*30_000_000)
        assert c.blend==1. and c.mode=='STRAIGHT_STABILIZED'
        assert c.update([],MAX_SPEED,[],211*30_000_000)[:2]==(0.,0.) and c.blend==0.
    for sign in (-1,1):
        c=Stage71Controller();y=sign*.065;psi=sign*.05;delta=0.;dt=.03;errors=[];history=[(y,psi)]*4
        for i in range(500):
            yy,pp=history.pop(0);history.append((y,psi));off=-yy/math.cos(pp)
            near=[stripe(off,-pp,noise=.002)]
            wide=[] if i%53==40 else [stripe(off,-pp,3.45,.002)]
            v,w,s=c.update(near,MAX_SPEED,wide,i*30_000_000)
            assert s=='TRACKING',(i,y,psi,s)
            demand=math.atan(L*w/v) if v else 0.
            delta+=max(-1.5*dt,min(1.5*dt,(demand-delta)*dt/.12))
            y+=v*math.sin(psi)*dt;psi+=v*math.tan(delta)/L*dt;errors.append(y)
        tail=max(map(abs,errors[-100:]));assert tail<.01,(sign,tail)
        print('delayed straight',sign,'max',max(map(abs,errors)),'tail',tail)
    print('Stage71 entry blending, exit angle, exact corner, acceleration and 11km/h PASS')
if __name__=='__main__':run()
