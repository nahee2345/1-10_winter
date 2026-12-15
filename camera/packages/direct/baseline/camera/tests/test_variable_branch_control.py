"""CPU synthetic invariants for experimental branch selection."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from variable_branch_control import BranchControl,wide_match
from stage71_camera_control import Stage71Controller
import numpy as np

def path(y,length=1.0):
    x=np.linspace(.15,length,31)
    a=np.column_stack((x,np.full(len(x),y)))
    return dict(points_xy_m=a.tolist(),length_m=float(x[-1]-x[0]))

c=BranchControl(Stage71Controller())
a=path(0);b=path(.15);wide=[path(0,3.2),path(.15,3.2)]
v,w,state=c.update([a],3.,wide,30_000_000)
assert state=='TRACKING'
v,w,state=c.update([a,b],3.,wide,60_000_000)
assert state=='TRACKING' and c.selected==1 and 0<v<=1.25
v,w,state=c.update([],3.,[],90_000_000)
assert v==w==0
assert wide_match(np.asarray(a['points_xy_m']),[path(0,3.2),path(0,3.2)]) is None
print('Branch continuity / ambiguous wide / missing vision synthetic invariants PASS')
