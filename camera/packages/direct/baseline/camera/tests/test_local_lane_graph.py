import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import numpy as np
from local_lane_graph import LocalGraph,combine

def line(y,x0=.2,x1=1.,scale="near"):
    x=np.linspace(x0,x1,81)
    return dict(points=np.c_[x,np.full_like(x,y)],heading=np.zeros_like(x),kind="WHITE",scale=scale,component=1)

def run():
    a,links=combine([line(0)],[line(0,.2,2.,'wide')])
    assert len(a)==1 and len(links)==1 and "wide_points" in a[0]
    g=LocalGraph()
    q=g.update(1_000_000_000,[line(0),line(.45)],(0,0,0),"odom")
    ids=[n["id"] for n in q["nodes"]]
    assert q["adjacency_candidates"]
    q=g.update(1_050_000_000,[line(0,.1,.9),line(.45,.1,.9)],(.1,0,0),"odom")
    assert [n["id"] for n in q["nodes"]]==ids
    q=g.update(1_100_000_000,[],(.1,0,0),"odom")
    assert all(n["state"]=="HISTORICAL_UNCONFIRMED" for n in q["nodes"])
    q=g.update(1_500_000_000,[],(.1,0,0),"odom");assert not q["nodes"]
    assert g.update(1_400_000_000,[],(0,0,0),"odom")["state"]=="TIME_RESET"
    assert g.update(1_600_000_000,[],None,"odom")["state"]=="POSE_UNAVAILABLE"
    print("local graph unit checks passed")
if __name__=="__main__":run()
