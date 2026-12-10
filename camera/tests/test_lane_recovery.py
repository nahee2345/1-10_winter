import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import numpy as np
from lane_recovery import recover

def line(y):
    x=np.linspace(.2,1.,81)
    return {"geometry":{"points_xy_m":np.c_[x,np.full_like(x,y)].tolist(),"heading_rad":np.zeros_like(x).tolist(),"curvature_inv_m":np.zeros_like(x).tolist()}}

def run():
    v=np.full((400,600),255,np.uint8)
    a=recover([line(.45),line(-.45)],[],v,.005)
    middle=[h for h in a["hypotheses"] if abs(h["points_xy_m"][0][1])<.001]
    assert len(middle)==2
    assert all(h["free_space"]=="UNKNOWN" and h["lane_id"] is None for h in middle)
    assert all(h["point_state"][0]=="INFERRED" for h in middle)
    b=recover([], [line(.65)],v,.005)
    assert any(abs(h["points_xy_m"][0][1])<.001 for h in b["hypotheses"])
    assert not recover([line(.45)],[],v,.005,"TRANSITION")["hypotheses"]
    assert not recover([],[],v,.005)["hypotheses"]
    c=recover([line(.45)],[],np.zeros_like(v),.005)
    assert all(not any(h["projected_in_valid_bev"]) for h in c["hypotheses"])
    assert not any(abs(h["points_xy_m"][0][1])<.01 for h in recover([line(.45),line(0)],[],v,.005)["hypotheses"])
    print("recovery hypothesis checks passed")
if __name__=="__main__":run()
