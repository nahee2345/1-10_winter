"""Exact mask/geometry acceptance tests on actual CUDA hardware."""
import cv2,numpy as np
from stripe_detector import components,thickness_pixels

def compare_components(gpu):
    count=0
    for h,w,res in ((31,33,.0025),(97,129,.005),(400,640,.0025),(600,600,.005)):
        for seed in range(12):
            rng=np.random.default_rng(seed)
            a=np.zeros((h,w),np.uint8)
            if seed==1:a.fill(255)
            elif seed==2:a[:,0]=255
            elif seed==3:cv2.rectangle(a,(3,3),(w-4,h-4),255,2)
            elif seed>=4:
                for _ in range(4):
                    pts=rng.integers([0,0],[w,h],(3,2)).astype(np.int32)
                    cv2.polylines(a,[pts],False,255,int(rng.integers(1,24)))
            # Compare membership independent of label numbering.
            n,labels,stats=gpu.labels(a)
            m,ref,rs,_=cv2.connectedComponentsWithStats(a,connectivity=8)
            assert n==m
            for k in range(1,n):
                ids=np.unique(ref[labels==k]);assert len(ids)==1 and ids[0]>0
                np.testing.assert_array_equal(stats[k],rs[ids[0]])
            for width in (.03,.05):
                np.testing.assert_array_equal(gpu(a,res,width),components(a,res,width))
                count+=1
    # Actual distance check, including a padded solid and a hollow footprint.
    for n in (5,17,31,63):
        a=np.ones((n,n),np.uint8);a[n//2,n//2]=0
        with gpu.cp.cuda.Device(gpu.device):
            d=gpu.cp.asnumpy(gpu.distances(a))
        ref=cv2.distanceTransform(cv2.copyMakeBorder(a,1,1,1,1,cv2.BORDER_CONSTANT,value=0),cv2.DIST_L2,5)[1:-1,1:-1]
        np.testing.assert_allclose(d,ref,rtol=0,atol=.002+n*.00005)
    return count
