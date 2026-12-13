import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import numpy as np
from stage75_geometry import reacquire,MAX_K

def guide(y,end):
    x=np.linspace(.18,end,35);a=np.c_[x,np.full_like(x,y)]
    return dict(points_xy_m=a.tolist(),length_m=end-.18)

def clear(p,k,h):return .10
p=np.ones((20,2));a=guide(0.,1.);b=guide(0.,3.)
r=reacquire([a],[b],p,clear)
assert r is not None and abs(r[0])<1e-9
assert reacquire([guide(.06,1.),guide(-.06,1.)],[guide(.06,3.),guide(-.06,3.)],p,clear) is None
assert reacquire([a],[guide(.20,3.)],p,clear) is None
assert reacquire([a],[b],p,lambda *a:.01) is None
assert reacquire([],[],p,clear) is None
assert reacquire([a],[b],np.empty((0,2)),clear) is None
r=reacquire([a,a],[b,b],p,clear)
assert r is not None and abs(r[0])<=MAX_K
print('PASS: unique agreement, ambiguous rejection, mismatched rejection, unsafe rejection, no vision, duplicate equivalence')
