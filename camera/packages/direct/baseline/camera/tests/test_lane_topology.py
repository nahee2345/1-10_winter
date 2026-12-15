import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import numpy as np,cv2
from lane_topology import inspect

def run():
    r=.005;v=np.full((240,240),255,np.uint8)
    for flip in (False,True):
        m=np.zeros_like(v)
        cv2.line(m,(120,220),(120,120),255,7)
        cv2.line(m,(120,120),(60,30),255,7)
        cv2.line(m,(120,120),(180,30),255,7)
        if flip:m=np.flipud(m).copy()
        q=inspect(m,v,r)
        assert q["state"]=="TRANSITION_SUSPECTED",q
        assert any(len(e["arms"])>=3 for e in q["junctions"])
        assert q["confirmed_lane_count"] is None
    m=np.zeros_like(v);cv2.line(m,(120,230),(120,10),255,7)
    assert not inspect(m,v,r)["junctions"]
    v[95:145]=0
    q=inspect(m,v,r)
    assert not q["junctions"]
    assert any(e["type"]=="OBSERVATION_LIMIT" for e in q["endpoints"])
    assert all(not e["physical_lane_end"] for e in q["endpoints"])
    assert not inspect(m,np.zeros_like(v),r)["junctions"]
    print("junction and observation-limit checks passed")
if __name__=="__main__":run()
