import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import numpy as np
from corridor_control import plan_corridor,steering,MAX_K,path_clearance

def guide(end,offset=0.,bend=0.):
    x=np.linspace(.15,end,100)
    return np.c_[x,offset+bend*x*x]
def edges(left=.225,right=-.225):
    x=np.linspace(.18,1.45,120)
    return np.vstack((np.c_[x,np.full_like(x,left)],np.c_[x,np.full_like(x,right)]))
near,wide=guide(1.),guide(3.5)
p=plan_corridor(near,wide,edges())
assert p is not None and p[2]==0 and abs(steering(p,2.))<1e-9 and 0<p[4]<15/3.6
p2=plan_corridor(near,wide,edges(.15,-.30)[np.tile(np.linspace(.18,1.45,120)>.55,2)])
assert p2 is not None and p2[2]<0 and steering(p2,1.)<0
assert plan_corridor(near,wide,edges(.10,-.10)) is None
assert plan_corridor(near,guide(3.5,.15),edges()) is None
assert plan_corridor(near,wide,np.empty((0,2))) is None
assert abs(steering(p2,1.))<=MAX_K
print('PASS straight, offset, narrow corridor rejection, mismatched guide, missing yellow, steering limit')
print('straight preview cap km/h',p[4]*3.6,'adjusted offset',p2[2],'clearance',p2[3])
