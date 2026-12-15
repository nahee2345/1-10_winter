"""CPU and GPU joint-color batch parity, including empty colors and unequal limits."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import cv2,numpy as np
from stripe_detector import finish,component_labels,thickness_pixels
from component_joint import finish_joint
from test_scale_parallel_equivalence import equal

def compare_joint(labeler=component_labels,mixed=None):
    count=0
    for h,w,res in ((31,33,.005),(100,140,.0025),(400,640,.0025),(600,600,.005)):
        for seed in range(8):
            rng=np.random.default_rng(seed)
            a=np.zeros((h,w),np.uint8);b=a.copy()
            for k,m in enumerate((a,b)):
                if seed==k:continue
                for off in (.2,.5,.8):
                    x=int(w*off)
                    cv2.line(m,(x,h-1),(min(w-1,x+seed),0),255,1+seed+3*k)
                if seed==5:cv2.rectangle(m,(2,2),(w//4,h//4),255,2)
                if seed==6:m.fill(255)
                if seed==7:m.fill(0)
            gray=rng.integers(0,256,(h,w),np.uint8);good=rng.random((h,w))>.15
            a[~good]=0;b[~good]=0
            calls=[]
            def rank(footprints,thresholds):
                calls.append(len(footprints))
                expected=[thickness_pixels(m,t) for m,t in zip(footprints,thresholds)]
                return expected if mixed is None else mixed(footprints,thresholds)
            actual=finish_joint(a,b,gray,good,res,labeler,rank)
            equal(finish(a,b,gray,good,res),actual)
            assert len(calls)<=1
            count+=1
    return count

if __name__=='__main__':
    cv2.setNumThreads(1);print('joint color CPU cases',compare_joint())
