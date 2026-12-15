import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import numpy as np
from local_lane_graph import LocalGraph
from maneuver_support import describe

def line(y):
    x=np.linspace(.2,1.,81)
    return dict(points=np.c_[x,np.full_like(x,y)],heading=np.zeros_like(x),kind="WHITE",scale="near",component=1)

def run():
    g=LocalGraph();stamp=1_000_000_000
    q=g.update(stamp,[line(0),line(.45)],(0,0,0),"fixture_static")
    d=describe(q,(0,0,0),[{"position_xy_m":[.8,0]}],stamp)
    assert len(d["lanes"])==2 and d["adjacent_pairs"]
    assert d["adjacent_pairs"][0]["target_side"]=="LEFT"
    assert abs(d["lanes"][0]["junction_candidate_s_from_first_m"]-.6)<.02
    assert d["ego_lane_id"] is None and d["maneuver_permission"]=="NOT_EVALUATED"
    assert d["lanes"][0]["usable_width_m"] is None
    assert describe(q,None,[],stamp)["state"]=="UNAVAILABLE"
    q=g.update(stamp+10_000_000,[],(0,0,0),"fixture_static")
    assert not describe(q,(0,0,0),[],stamp+10_000_000)["lanes"]
    print("maneuver diagnostic checks passed")
if __name__=="__main__":run()
