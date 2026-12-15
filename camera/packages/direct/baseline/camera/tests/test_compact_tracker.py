"""CPU exact preparation and path parity against both existing references."""
import sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import cv2,numpy as np
from directional_tracker import trace
from cuda_tracker import prepare
from compact_tracker import prepare_compact
from native_tracker import NativeTracker
from test_tracker_stage28_equivalence import cases
from test_scale_parallel_equivalence import equal

def compare_compact(native,compact):
    a=[];b=[]
    def extra():
        for h,w,r in ((1,1,.005),(97,129,.005),(400,640,.0025),(600,600,.005)):
            m=np.zeros((h,w),np.uint8);v=np.full_like(m,255)
            yield m,v,r,.03
            cv2.line(m,(w//2,h-1),(w//2,0),255,5)
            v[:,::5]=0
            yield m,v,r,.05
            v[:]=0
            yield m,v,r,.03
    from itertools import chain
    for i,(m,v,r,width) in enumerate(chain(cases(),extra())):
        equal(prepare(m,v,r,.18),prepare_compact(m,v,r,.18))
        expected=trace(m,v,r,expected_width=width)
        t=time.perf_counter();old=native(m,v,r,expected_width=width);a.append((time.perf_counter()-t)*1000)
        t=time.perf_counter();new=compact(m,v,r,expected_width=width);b.append((time.perf_counter()-t)*1000)
        try:equal(expected,old);equal(expected,new)
        except AssertionError as e:raise AssertionError('compact path case '+str(i)) from e
    print('compact cases',len(a),'native_median_ms',float(np.median(a)),'compact_median_ms',float(np.median(b)))
    return len(a)
if __name__=='__main__':
    cv2.setNumThreads(1);compare_compact(NativeTracker(),NativeTracker(compact=True))
