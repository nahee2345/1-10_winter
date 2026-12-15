"""Packed-label partition and filter parity using CPU or CUDA labeler."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import cv2,numpy as np
from component_packing import paired_labels
from stripe_detector import component_labels,components

def compare_packing(labeler):
    count=0
    for h,w,res in ((1,1,.005),(31,33,.0025),(97,129,.005),(400,640,.0025),(600,600,.005)):
        for seed in range(12):
            rng=np.random.default_rng(seed)
            a=np.zeros((h,w),np.uint8);b=a.copy()
            if seed==1:a.fill(255)
            elif seed==2:b.fill(255)
            elif seed==3:a[-1,:]=255;b[0,:]=255
            elif seed>=4:
                for m in (a,b):
                    for _ in range(5):
                        pts=rng.integers([0,0],[w,h],(3,2)).astype(np.int32)
                        cv2.polylines(m,[pts],False,255,int(rng.integers(1,16)))
                if seed==5:a.fill(0)
                if seed==6:b.fill(0)
            results=paired_labels(a,b,labeler)
            for m,data,width in zip((a,b),results,(.03,.05)):
                n,lab,st=data;rn,rl,rs=component_labels(m)
                assert n==rn
                np.testing.assert_array_equal(lab>0,m>0)
                for k in range(1,n):
                    ids=np.unique(rl[lab==k]);assert len(ids)==1 and ids[0]>0
                    np.testing.assert_array_equal(st[k],rs[ids[0]])
                np.testing.assert_array_equal(components(m,res,width),
                                              components(m,res,width,labeler=lambda _:data))
                count+=1
    return count
if __name__=='__main__':
    cv2.setNumThreads(1)
    print('packed component CPU cases',compare_packing(component_labels))
