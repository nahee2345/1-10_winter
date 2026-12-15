import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import numpy as np
from scipy.spatial.transform import Rotation
from ground_bev import GroundBEV
from lens_pipeline import calibration
from attitude_geometry import rigid,planar_pose,fixture_optical

def run():
    size,K,_=calibration()
    fixed=GroundBEV(K,size,.28,35,1.,.8,.0025)
    optical=fixture_optical(.28,35)
    corrected=GroundBEV(K,size,.28,35,1.,.8,.0025,optical_from_ground=optical)
    np.testing.assert_array_equal(fixed.geometric,corrected.geometric)
    np.testing.assert_allclose(fixed.mx,corrected.mx,atol=.001,rtol=0)
    np.testing.assert_allclose(fixed.my,corrected.my,atol=.001,rtol=0)
    errors=[];uncorrected=[]
    for roll in (-8,0,8):
        for pitch in (27,35,43):
            R0,_=fixture_optical(.28,pitch)
            R=R0@Rotation.from_euler('x',roll,degrees=True).as_matrix()
            C=np.array([0.,0.,.28]);t=-R@C
            b=GroundBEV(K,size,.28,35,1.,.8,.0025,optical_from_ground=(R,t))
            for r,c in [(100,319),(160,260),(200,380)]:
                if not b.geometric[r,c] or not fixed.geometric[r,c]:continue
                expected=np.array([(b.rows-r-.5)*b.resolution,(b.cols/2-c-.5)*b.resolution])
                def intersect(u,v):
                    ray=R.T@np.linalg.solve(K,[u,v,1.])
                    return (C-C[2]/ray[2]*ray)[:2]
                errors.append(np.linalg.norm(intersect(b.mx[r,c],b.my[r,c])-expected))
                uncorrected.append(np.linalg.norm(intersect(fixed.mx[r,c],fixed.my[r,c])-expected))
    assert len(errors)>=20 and max(errors)<1e-5 and max(uncorrected)>.05
    print("ray-plane cases",len(errors),"max_corrected_m",max(errors),"max_fixed_m",max(uncorrected))
    R,t=rigid(Rotation.from_euler('z',.7).as_quat(),[1,2,0])
    np.testing.assert_allclose(planar_pose(R,t),[1,2,.7])
    for fn in [lambda:rigid([0,0,0,0],[0,0,0]),lambda:planar_pose(Rotation.from_euler('x',.1).as_matrix(),t),lambda:GroundBEV(K,size,.28,35,1.,.8,.0025,optical_from_ground=(optical[0],-optical[0]@np.array([.05,0,.28])))]:
        try:fn()
        except ValueError:pass
        else:raise AssertionError("invalid pose accepted")
if __name__=="__main__":run()
