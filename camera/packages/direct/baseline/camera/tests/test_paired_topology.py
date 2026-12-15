"""CPU-only delegation regression for optional independent paired skeletons."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import cv2,numpy as np
from lane_topology import thin,inspect_both
from test_scale_parallel_equivalence import equal

class PairReference:
    paired=True
    def __init__(self):self.calls=0
    def pair(self,a,b):
        self.calls+=1
        return thin(a),thin(b)
    def __call__(self,*args):raise AssertionError('unexpected separate invocation')

def run():
    a=np.zeros((100,110),np.uint8);b=a.copy();v=np.full_like(a,255)
    cv2.line(a,(50,99),(50,0),255,7)
    cv2.line(b,(10,99),(70,0),255,9)
    v[:8]=0
    p=PairReference()
    equal(inspect_both(a,b,v,.005),inspect_both(a,b,v,.005,p))
    assert p.calls==1
    try:inspect_both(a,b[:10],v,.005,p)
    except ValueError:pass
    else:raise AssertionError('invalid geometry accepted')
    assert p.calls==1
    print('paired topology delegation PASS')
if __name__=='__main__':run()
