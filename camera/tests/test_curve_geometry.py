import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import numpy as np
import cv2
from curve_geometry import analyse

def run():
    r=.005;h=400;w=600;valid=np.full((h,w),255,np.uint8)
    for radius,sign in [(None,1),(.5,1),(.5,-1),(.4,1),(.95,-1)]:
        s=np.linspace(0,.65,34)
        p=np.column_stack((.15+s,np.zeros_like(s))) if radius is None else np.column_stack((.15+radius*np.sin(s/radius),sign*radius*(1-np.cos(s/radius))))
        pix=np.rint(np.column_stack((w/2-.5-p[:,1]/r,h-.5-p[:,0]/r))).astype(np.int32)
        mask=np.zeros_like(valid);cv2.polylines(mask,[pix],False,255,7)
        q=analyse(p,mask,valid,r)
        assert q is not None
        k=np.asarray(q["curvature_inv_m"]);a=np.asarray(q["s_m"]);interior=(a>.08)&(a<a[-1]-.08)
        expected=0 if radius is None else sign/radius
        assert abs(np.median(k[interior])-expected)<.12
        assert q["interior_ideal_limit_exceeded"]==(radius is not None and radius<.48335)
        print(radius,sign,q["peak_abs_curvature_inv_m"],q["interior_ideal_limit_exceeded"])
        assert analyse(p,mask,np.zeros_like(valid),r) is None
        assert analyse(p,np.zeros_like(mask),valid,r) is None
if __name__=="__main__":run()
