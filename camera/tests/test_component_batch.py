"""CPU reference test of deferred component-thickness decisions."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import cv2,numpy as np
from stripe_detector import components,thickness_pixels
def run():
    count=0
    for seed in range(16):
        a=np.zeros((100,140),np.uint8)
        for x in (20,60,100):cv2.line(a,(x,99),(x+seed,0),255,3+seed)
        cv2.rectangle(a,(115,10),(135,40),255,2)
        for width in (.03,.05):
            calls=[]
            def batch(masks,t):
                calls.append(len(masks))
                return [thickness_pixels(m,t) for m in masks]
            np.testing.assert_array_equal(components(a,.005,width),
                                          components(a,.005,width,thickness_batch=batch))
            assert len(calls)==1 and calls[0]>0
            count+=1
    print('deferred component decision parity',count)
if __name__=='__main__':run()
