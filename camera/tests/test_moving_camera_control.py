import sys,math
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from moving_camera_control import command,MAX_K,MAX_SPEED,CORNER_SPEED,CameraController

def path(y,end=.68):
    return dict(points_xy_m=[[float(x),y] for x in np.arange(.28,end+.001,.04)],length_m=end-.28)
def curve(sign=1,r=.55,entry=.65):
    pts=[[float(x),0.] for x in np.arange(.28,entry,.025)]
    pts += [[entry+r*math.sin(t),sign*r*(1-math.cos(t))] for t in np.arange(0,1.5,.045)]
    return dict(points_xy_m=pts,length_m=entry-.28+1.45*r)
def run():
    assert command([path(0),path(.45),path(-.45)])[:2]==(.3,0.)
    assert command([path(.1)])[1]>0
    assert command([path(-.1)])[1]<0
    assert command([path(.45)])[0]==0
    assert command([path(.1),path(-.1)])[0]==0
    assert command([])[0]==0
    assert abs(command([path(.2)])[1])<=.3*MAX_K
    for offset in (-.2,.1,.2):
        v,w,state=command([path(offset)],8./3.6)
        assert state=='TRACKING' and v==8./3.6 and abs(w)<=v*MAX_K+1e-12
    straight=path(0,3.)
    assert command([path(0)],MAX_SPEED,[straight])[:2]==(MAX_SPEED,0.)
    assert command([path(0)],MAX_SPEED)[0]==CORNER_SPEED
    assert command([path(0)],MAX_SPEED,[path(.45,3.)])[0]==CORNER_SPEED
    assert command([path(0)],MAX_SPEED,[straight,straight])[0]==CORNER_SPEED
    for sign in (-1,1):
        near=path(0,.56);v,w,state=command([near],MAX_SPEED,[curve(sign)])
        assert CORNER_SPEED<=v<MAX_SPEED and state=='TRACKING'
        arc=curve(sign,entry=.30)
        v,w,state=command([arc],MAX_SPEED,[arc])
        assert 0<v<=CORNER_SPEED and sign*w>0 and abs(w)<=v*MAX_K+1e-12
    assert command([path(.15)],MAX_SPEED,[path(.15,3.)])[0]<=4./3.6
    assert command([path(.15)],MAX_SPEED,[path(.15,3.)],-.01)[2]=='LANE_CONTINUITY_LOST'
    c=CameraController();v,_,_=c.update([path(0)],MAX_SPEED,[straight],0)
    assert v<=.30
    for i in range(1,31):v,_,_=c.update([path(0)],MAX_SPEED,[straight],i*100_000_000)
    assert v==MAX_SPEED
    v,_,_=c.update([],MAX_SPEED,[],3_100_000_000);assert v==0
    v,_,state=c.update([path(.15)],MAX_SPEED,[path(.15,3.)],3_200_000_000)
    assert v==0 and state=='LANE_CONTINUITY_LOST'
    assert command([],MAX_SPEED)[0]==0
    # Multiple near candidates: resolve only one continuous stripe.
    assert command([path(.02),path(-.19)],MAX_SPEED,[straight],0.)[2]=='TRACKING'
    assert command([path(.02),path(-.02)],MAX_SPEED,[straight],0.)[0]==0
    c=CameraController();c.update([path(0)],MAX_SPEED,[straight],0)
    for i in range(1,6):
        v,w,state=c.update([],MAX_SPEED,[straight],i*30_000_000)
        assert 0<v<=3./3.6 and state=='RECOVERING_WIDE'
    assert c.update([],MAX_SPEED,[straight],180_000_000)[0]==0
    assert c.update([],MAX_SPEED,[path(.45,3.)],210_000_000)[0]==0
    assert c.update([path(0)],MAX_SPEED,[straight],240_000_000)[2]=='TRACKING'
    for bad in (MAX_SPEED+.001,3.,float('nan'),0.):
        try:command([path(0)],bad)
        except ValueError:pass
        else:raise AssertionError('invalid speed accepted')
    print('camera-only control guards + 10/6 preview, fallback, continuity and recovery PASS')
if __name__=='__main__':run()
