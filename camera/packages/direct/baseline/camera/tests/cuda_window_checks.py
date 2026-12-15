"""Compare both CUDA window implementations, including reflect101 and partial chunks."""
import numpy as np
from stripe_detector import detect
from test_scale_parallel_equivalence import equal
def compare_windows(direct,rolling):
    rng=np.random.default_rng(430)
    count=0
    for h,w in ((1,1),(1,17),(17,1),(3,5),(15,16),(16,17),(17,31),(31,33),(97,129),(400,640),(600,600)):
        im=rng.integers(0,256,(h,w,3),dtype=np.uint8)
        valid=rng.choice(np.array([0,255,255,255],np.uint8),size=(h,w))
        for res in (.0025,.005):
            for polarity in ('bright','dark'):
                equal(direct.raw(im,valid,res,polarity),rolling.raw(im,valid,res,polarity))
                equal(direct(im,valid,res,polarity),rolling(im,valid,res,polarity))
                count+=1
    return count
