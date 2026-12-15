"""Exact hardware parity for independent masks packed into one launch domain."""
import cv2,numpy as np
from lane_topology import thin,inspect_both
from test_scale_parallel_equivalence import equal
def compare_pairs(single,paired):
    count=0
    for h,w in ((1,1),(3,3),(15,17),(97,129),(400,640),(600,600)):
        for seed in range(8):
            rng=np.random.default_rng(seed)
            a=np.zeros((h,w),np.uint8);b=np.zeros_like(a)
            v=np.full_like(a,255)
            if seed==1:a[:]=255
            elif seed==2:b[:]=255
            elif seed>=3:
                for image in (a,b):
                    for _ in range(4):
                        pts=rng.integers([0,0],[w,h],size=(3,2)).astype(np.int32)
                        cv2.polylines(image,[pts],False,255,int(rng.integers(1,12)))
                if seed==4:v[:max(1,h//4)]=0
                if seed==5:v[:]=0
            # Avoid the reference iteration cap on huge full masks by using
            # only narrow full-height edge strips in the large cases.
            if seed in (1,2) and min(h,w)>20:
                a[:,20:]=0;b[:,20:]=0
            x=(a>0)&(v==255);y=(b>0)&(v==255)
            u,z=paired.pair(x,y)
            np.testing.assert_array_equal(u,single(x))
            np.testing.assert_array_equal(z,single(y))
            np.testing.assert_array_equal(u,thin(x))
            np.testing.assert_array_equal(z,thin(y))
            equal(inspect_both(a,b,v,.005,single),inspect_both(a,b,v,.005,paired))
            count+=1
    return count
