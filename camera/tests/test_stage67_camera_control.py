import math,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from stage60_camera_control import command,MAX_SPEED as BASE_SPEED
from stage67_camera_control import Stage67Controller,MAX_SPEED,CORNER_MAX,curve_speed,plan

def path(y=0.,end=.95):
    x=np.arange(.28,end,.025)
    return dict(points_xy_m=np.column_stack((x,np.full_like(x,y))).tolist(),length_m=end-.28)
def curve(r=.5,sign=1,entry=.8):
    p=[[float(x),0.] for x in np.arange(.28,entry,.025)]
    p.extend([[entry+r*math.sin(t),sign*r*(1-math.cos(t))] for t in np.arange(0.,1.5,.025)])
    return dict(points_xy_m=p,length_m=entry-.28+1.475*r)
def run():
    for r in (.5,.55):assert abs(curve_speed(1/r)-math.sqrt(2*r))<1e-12
    assert 5.5<curve_speed(1/.95)*3.6<5.6
    assert 6.99<curve_speed(1/1.4)*3.6<=7.
    c=Stage67Controller()
    for i in range(120):
        v,w,state=c.update([path()],MAX_SPEED,[path(end=2.9)],i*30_000_000)
        assert state=='TRACKING' and w==0.
    assert v==MAX_SPEED
    v,w,state=c.update([path()],MAX_SPEED,[path(end=1.4)],3_600_000_000)
    assert v<MAX_SPEED
    for i,sign in enumerate((-1,1)):
        v,w,state=c.update([path(end=.56)],MAX_SPEED,[curve(sign=sign)],3_630_000_000+i*30_000_000)
        assert 0<v<MAX_SPEED and w==0.
        p=path(.19*sign);rv,rw,rs=command([p],BASE_SPEED)
        v,w,state=c.update([p],MAX_SPEED,[],3_690_000_000+i*30_000_000)
        assert state==rs and 0<v<=BASE_SPEED and abs(w/v-rw/rv)<1e-12
    assert c.update([],MAX_SPEED,[],3_800_000_000)[:2]==(0.,0.)
    assert c.update([path(),path(.1)],MAX_SPEED,[],3_830_000_000)[:2]==(0.,0.)
    print('Stage67 speed envelope, visibility, brake preview and Stage60 curvature PASS')
if __name__=='__main__':run()
