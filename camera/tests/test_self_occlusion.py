"""Static exclusion regression: only fixed vehicle envelope invalidated, not filled."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import cv2,numpy as np
from ground_bev import GroundBEV
from self_occlusion import fixture_exclusion,HARDWARE_SHA
from directional_tracker import trace
from stripe_detector import detect
from lens_pipeline import calibration

def run():
    size,K,_=calibration()
    meta=dict(hardware_sha=HARDWARE_SHA,mode='STATIC_VISUAL_ONLY',dynamic_physics_verified=False,
              base_xyz_m=[.1285,0,.2665],height_m=.30,pitch_deg=39.)
    extent=fixture_exclusion(meta)
    for bad in (dict(height_m=.28),dict(mode='MOVING'),dict(hardware_sha='unknown')):
        try:fixture_exclusion(dict(meta,**bad))
        except ValueError:pass
        else:raise AssertionError('unsupported geometry accepted')
    for forward,lateral,res in ((1.,.8,.0025),(3.,1.5,.005)):
        original=GroundBEV(K,size,.30,39.,forward,lateral,res)
        masked=GroundBEV(K,size,.30,39.,forward,lateral,res,self_exclusion=extent)
        # CPU projection validity and all nonexcluded pixels unchanged.
        src=np.full((size[1],size[0],3),180,np.uint8);v=np.full(size[::-1],255,np.uint8)
        before,valid=original.project(src,v);after,support=masked.project(src,v)
        zone=masked.self_excluded
        assert np.any(zone&original.geometric)
        assert not np.any(support[zone]) and not np.any(after[zone])
        np.testing.assert_array_equal(after[~zone],before[~zone])
        np.testing.assert_array_equal(support[~zone],valid[~zone])
        # Construct a metric white-line image with bright connected ego patches.
        im=np.zeros_like(before);h,w=valid.shape
        x=(h-np.arange(h)-.5)*res;y=(w/2-np.arange(w)-.5)*res
        for lateral_center in (-.45,0.,.45):
            im[:,abs(y-lateral_center)<=.015]=230
        patch=(x[:,None]<=.20)&(x[:,None]>=.10)&(abs(y[None,:])<=.12)
        im[patch]=255
        im[support==0]=0
        result=detect(im,support,res)
        paths=trace(result['center'],support,res)['paths']
        assert len(paths)==3,paths
        assert abs(paths[0]['anchor_y_m'])<.025
        assert paths[0]['points_xy_m'][0][0]>.27
        assert not np.any(result['center'][zone])
    print('stationary self-exclusion: 2 scales PASS')
if __name__=='__main__':run()
