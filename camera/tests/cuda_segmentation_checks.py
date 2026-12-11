"""GPU-required stress tests for color and local-statistics parity."""
import cv2,numpy as np
from stripe_detector import detect
from test_scale_parallel_equivalence import equal
def stress_detector(detector):
    count=0
    for seed in range(16):
        rng=np.random.default_rng(seed)
        for res in (.0025,.005):
            h,w=(97,129) if seed%2 else (400,640)
            im=rng.integers(0,256,(h,w,3),dtype=np.uint8)
            if seed%2==0:
                im[:]=30
                cv2.line(im,(w//2,h-1),(w//2-30,0),(240,240,240),12)
                cv2.line(im,(10,h-1),(w//4,0),(0,220,220),20)
            valid=np.full((h,w),255,np.uint8)
            if seed%3==0:valid[:h//3,:w//2]=0
            if seed==15:valid[:]=0
            for polarity in ('bright','dark'):
                _,_,gray=detector.raw(im,valid,res,polarity)
                np.testing.assert_array_equal(gray,cv2.cvtColor(im,cv2.COLOR_BGR2GRAY))
                equal(detect(im,valid,res,polarity),detector(im,valid,res,polarity))
                count+=1
    return count
