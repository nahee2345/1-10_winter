"""Regression: exact Stage60 curvature, independent speed and fail-closed behavior."""
import math,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from stage60_camera_control import command as original
from stage66_camera_control import Stage66Controller,MAX_SPEED,CORNER_SPEED,curve_speed

def path(y=0.,end=.95):
    x=np.arange(.28,end,.025)
    return dict(points_xy_m=np.column_stack((x,np.full_like(x,y))).tolist(),length_m=end-.28)
def arc(r=.5,sign=1):
    # Circle through rear axle; use only forward observed arc.
    t=np.linspace(.65,1.42,40)
    x=r*np.sin(t)-.1285;y=sign*r*(1-np.cos(t))
    return dict(points_xy_m=np.column_stack((x,y)).tolist(),length_m=r*(t[-1]-t[0]))
def run():
    c=Stage66Controller(True)
    for i,paths in enumerate(([path()],[path(.1)],[path(-.1)],[],[path(.1),path(-.1)],[arc()])):
        assert c.update(paths,CORNER_SPEED,[],i*30_000_000)==original(paths,CORNER_SPEED)
    c=Stage66Controller()
    for i in range(100):
        v,w,state=c.update([path()],MAX_SPEED,[path(end=2.9)],i*30_000_000)
        assert state=='TRACKING' and w==0.
    assert v==MAX_SPEED
    v,w,state=c.update([path()],MAX_SPEED,[],3_000_000_000)
    assert v<=CORNER_SPEED
    for sign in (-1,1):
        # Use a visible off-axis line as a deterministic high-curvature input.
        p=path(.19*sign)
        ref_v,ref_w,ref_state=original([p],CORNER_SPEED)
        v,w,state=c.update([p],MAX_SPEED,[],3_030_000_000)
        assert state==ref_state and v>0
        assert abs(w/v-ref_w/ref_v)<1e-12 and v<=CORNER_SPEED
    assert curve_speed(2.)*3.6==3.6
    assert curve_speed(.5)==CORNER_SPEED
    assert c.update([],MAX_SPEED,[],3_060_000_000)[0:2]==(0.,0.)
    print('Stage60 exact steering and Stage66 independent speed guards PASS')
if __name__=='__main__':run()
