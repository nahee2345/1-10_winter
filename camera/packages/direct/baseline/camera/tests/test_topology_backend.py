"""CPU regression for pluggable topology: delegation and failure propagation."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import numpy as np,cv2
from lane_topology import inspect_both,thin
from test_scale_parallel_equivalence import equal
def run():
    a=np.zeros((100,100),np.uint8);b=a.copy();v=np.full_like(a,255)
    cv2.line(a,(50,99),(50,0),255,7);cv2.line(b,(10,99),(70,0),255,9)
    v[:8]=0
    calls=[]
    def wrapped(mask):
        calls.append(mask.copy());return thin(mask)
    equal(inspect_both(a,b,v,.005),inspect_both(a,b,v,.005,wrapped))
    assert len(calls)==2
    assert np.array_equal(calls[0],(a>0)&(v==255))
    assert np.array_equal(calls[1],(b>0)&(v==255))
    def fail(_):raise RuntimeError('backend unavailable')
    try:inspect_both(a,b,v,.005,fail)
    except RuntimeError:pass
    else:raise AssertionError('silent fallback')
    print('topology backend delegation checks passed')
if __name__=='__main__':run()
