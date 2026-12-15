import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import numpy as np
from ground_bev import GroundBEV
from lens_pipeline import calibration

def test_geometry():
    size,K,_=calibration()
    b=GroundBEV(K,size,.28,35,1.,.8,.0025)
    # Independently derive a ray-plane intersection from a sampled map pixel.
    r,c=100,319
    u,v=b.mx[r,c],b.my[r,c]
    assert b.geometric[r,c]
    a=np.deg2rad(35);down=(v-K[1,2])/K[1,1];right=(u-K[0,2])/K[0,0]
    t=.28/(np.sin(a)+down*np.cos(a))
    x=t*(np.cos(a)-down*np.sin(a));y=-t*right
    assert abs(x-(b.rows-r-.5)*b.resolution)<1e-5
    assert abs(y-(b.cols/2-c-.5)*b.resolution)<1e-5
    im=np.full(size[::-1]+(3,),200,np.uint8);valid=np.full(size[::-1],255,np.uint8)
    out,mask=b.project(im,valid)
    assert np.all(out[mask==0]==0) and np.any(mask==255)
    out,mask=b.project(im,np.zeros_like(valid));assert not mask.any() and not out.any()
    print('metric projection and invalid support checks passed')
if __name__=='__main__':test_geometry()
