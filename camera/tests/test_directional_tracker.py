import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import cv2,numpy as np
from directional_tracker import trace

def test():
    r=.005;h=400;w=600
    valid=np.full((h,w),255,np.uint8)
    for sign in (-1,1):
        mask=np.zeros((h,w),np.uint8)
        # Straight seed followed by a radius 0.5 m turn through 100 degrees.
        t=np.linspace(0,np.deg2rad(100),250)
        x=np.r_[np.linspace(.01,.25,30),.25+.5*np.sin(t)]
        y=np.r_[np.zeros(30),sign*.5*(1-np.cos(t))]
        pix=np.rint(np.column_stack((w/2-.5-y/r,h-.5-x/r))).astype(np.int32)
        cv2.polylines(mask,[pix],False,255,6)
        cv2.line(mask,(80,80),(80,150),255,6)
        q=trace(mask,valid,r)
        assert len(q["paths"])==1,q
        assert q["unanchored_components"]
        p=np.asarray(q["paths"][0]["points_xy_m"])
        assert q["paths"][0]["length_m"]>.65,q
        assert abs(p[-1,1])>.25
        assert np.sign(p[-1,1])==sign
        print(sign,q["paths"][0]["length_m"],p[-1])
    assert trace(mask,np.zeros_like(valid),r)["state"]=="NO_ANCHORED_PATH"
if __name__=="__main__":test()
