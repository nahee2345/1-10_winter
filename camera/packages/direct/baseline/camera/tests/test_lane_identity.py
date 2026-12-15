import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import numpy as np
from lane_identity import classify
from local_lane_graph import LocalGraph

def line(y=0,scale="near",yaw=0):
    x=np.linspace(.15,.95,81);p=np.c_[x,np.full_like(x,y)]
    c,s=np.cos(yaw),np.sin(yaw)
    return dict(points=p@np.array([[c,s],[-s,c]]),heading=np.full_like(x,yaw),kind="WHITE",scale=scale,component=1)

def event(yaw,merge=False):
    c,s=np.cos(yaw),np.sin(yaw);R=np.array([[c,s],[-s,c]])
    arms=[[-.15,0],[.15,.09],[.15,-.09]]
    if merge:arms=[[-x,-y] for x,y in arms]
    return dict(position_xy_m=(np.array([.5,0])@R).tolist(),arms=[dict(direction_xy=(np.array(v)@R).tolist()) for v in arms])
def run():
    g=LocalGraph()
    for i in range(3):
        t=1_000_000_000+i*20_000_000
        q=g.update(t,[line(),line(.45)],(0,0,0),"fixture_static")
        a=classify(q,(0,0,0),[event(0)],t)
    assert a["ego_state"]=="PERSISTENT_NEAR_CANDIDATE" and a["ego_lane_id"] is None
    assert a["junctions"][0]["classification"]=="SPLIT_CANDIDATE"
    t+=20_000_000;q=g.update(t,[],(0,0,0),"fixture_static")
    assert classify(q,(0,0,0),[],t)["ego_state"]=="UNKNOWN"
    t+=20_000_000;q=g.update(t,[line()],(0,0,0),"fixture_static")
    assert classify(q,(0,0,0),[],t)["ego_state"]=="NEW_NEAR_CANDIDATE"
    for yaw in (0,1.5,2.1,-2.1):
        for merge in (False,True):
            g=LocalGraph();q=g.update(t,[line(yaw=yaw)],(0,0,0),"fixture_static")
            a=classify(q,(0,0,0),[event(yaw,merge)],t)
            assert a["junctions"][0]["classification"]==("MERGE_CANDIDATE" if merge else "SPLIT_CANDIDATE")
    for obs,expected in [([line(.45)],"UNKNOWN"),([line(scale="wide")],"UNKNOWN"),([line(-.1),line(.1)],"AMBIGUOUS_NEAR_CANDIDATES")]:
        g=LocalGraph();q=g.update(t,obs,(0,0,0),"fixture_static")
        assert classify(q,(0,0,0),[],t)["ego_state"]==expected
    assert classify(q,None,[],t)["ego_state"]=="UNKNOWN"
    assert classify(q,(0,0,0),[],t+1)["ego_state"]=="UNKNOWN"
    print("near identity persistence, ambiguity, stale and rotated junction direction checks passed")
if __name__=="__main__":run()
