"""Actual device rank parity, including variable shapes and mixed footprints."""
import numpy as np,cv2

def compare_batches(single,batch):
    rng=np.random.default_rng(49);count=0
    for seed in range(16):
        masks=[]
        for j in range(1+seed%7):
            h,w=map(int,rng.integers(1,100,2))
            a=(rng.random((h,w))>.35).astype(np.uint8)
            a[h//2,w//2]=1
            if j%3==0:a[:]=1
            if j%3==1:cv2.circle(a,(w//2,h//2),max(1,min(h,w)//4),0,-1);a[0,0]=1
            masks.append(a)
        for t in (6.3,12.6,21.,None):
            expected=[single.thickness(a,t) for a in masks]
            actual=batch.batch(masks,t)
            np.testing.assert_array_equal(expected,actual)
            count+=len(masks)
    return count
