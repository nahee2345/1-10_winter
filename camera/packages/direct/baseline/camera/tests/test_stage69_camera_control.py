"""Regression for optional fast straight mode; no Gazebo or GPU needed."""
import math,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from stage68_camera_control import Stage68Controller,FAST_SPEED,FAST_PREVIEW,MAX_SPEED
from stage67_camera_control import curve_speed
from test_stage68_camera_control import stripe,arc
def run():
    assert 3.02<FAST_PREVIEW<3.04
    assert abs(curve_speed(2.)*3.6-3.6)<1e-9
    a=[stripe()];wide=[stripe(end=3.45)]
    c=Stage68Controller(fast=True);old=Stage68Controller()
    for i in range(180):
        stamp=i*30_000_000
        v,w,s=c.update(a,FAST_SPEED,wide,stamp)
        vv,ww,ss=old.update(a,MAX_SPEED,wide,stamp)
        assert s==ss=='TRACKING' and abs(w)<1e-9 and abs(ww)<1e-9
        assert vv<=MAX_SPEED and v<=FAST_SPEED
    assert v==FAST_SPEED and abs(c.lookahead_m-1.30)<1e-9
    v,w,s=c.update(a,FAST_SPEED,[stripe(end=2.85)],5_400_000_000)
    assert v<=MAX_SPEED and c.fast_stable_time==0.
    v,w,s=c.update([stripe(.024)],FAST_SPEED,[stripe(.024,end=3.45)],5_430_000_000)
    assert v<=MAX_SPEED and c.fast_stable_time==0.
    for j,r in enumerate((.50,.95,1.40)):
        p=arc(r);stamp=5_460_000_000+j*30_000_000
        v,w,s=c.update([p],FAST_SPEED,[p],stamp)
        vv,ww,ss=old.update([p],MAX_SPEED,[p],stamp)
        assert s==ss and c.lookahead_m==.55
        if v and vv:assert abs(w/v-ww/vv)<1e-12
    assert c.update([],FAST_SPEED,[],5_600_000_000)[:2]==(0.,0.)
    print('Stage69 preview guard, 11km/h command, unchanged corner curvature PASS')
if __name__=='__main__':run()
