import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import numpy as np
from stage77_curve import choose_arc,arc,MAX_K,CAMERA_X
from yellow_envelope_control import clearance

def guide(k):
    p=arc(k,np.linspace(.30,1.1,100));p[:,0]-=CAMERA_X;return p
def edges(k,width=.27):
    s=np.linspace(.1,1.5,180);p=arc(k,s);t=k*s
    n=np.column_stack((-np.sin(t),np.cos(t)))
    return np.vstack((p+width*n,p-width*n))
for k in (0.,1.1,-1.1,1.8,-1.8):
    r=choose_arc(guide(k),edges(k,.30),clearance,0.)
    assert r is not None,(k,r)
    assert abs(r[0])<=MAX_K and r[1]>0 and abs(r[0]-k)<.5,(k,r)
assert choose_arc(guide(0.),edges(0.,.10),clearance,0.) is None
assert choose_arc(guide(0.),np.empty((0,2)),clearance,0.) is None
p=edges(0.,.30);p=np.vstack((p,np.c_[np.linspace(.85,1.2,30),np.full(30,.05)]))
r=choose_arc(guide(0.),p,clearance,0.)
assert r is not None and r[3]<.55,r
print('Stage77 curved arcs, overlap rejection, missing yellow, short recovery PASS')
