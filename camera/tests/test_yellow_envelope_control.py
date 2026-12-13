"""Synthetic geometric guard checks; not a Gazebo drive test."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import numpy as np
from yellow_envelope_control import YellowGuard,yellow_points,clearance,visible_near_boundary
def line(y,x0=.2,x1=1.2):
    x=np.linspace(x0,x1,101);return np.column_stack((x,np.full_like(x,y)))
g=YellowGuard()
p=np.vstack((line(.225),line(-.225)))
assert g.apply(2.0,0.,'TRACKING',p)==(2.0,0.,'TRACKING')
assert clearance(line(.10),0.,.5)<0
v,w,state=g.apply(1.5,0.,'TRACKING',line(.15,.65,1.2))
assert state=='TRACKING' and v>0 and w<0 and g.adjusted==1,(v,w,state,g.clearance)
v,w,state=g.apply(1.0,0.,'TRACKING',line(.05,.20,.30))
assert v==w==0 and state=='YELLOW_PATH_UNSAFE'
assert g.apply(0.,0.,'CENTRAL_PATH_UNCERTAIN',p)==(0.,0.,'CENTRAL_PATH_UNCERTAIN')
mask=np.zeros((400,640),np.uint8);mask[201,321]=255
a=yellow_points(mask,.0025)
assert len(a)==1 and abs(a[0,1])<.01
assert visible_near_boundary(p) and not visible_near_boundary(line(.8))
print('Synthetic yellow swept-envelope straight, correction, overlap stop, raster occupancy PASS')
