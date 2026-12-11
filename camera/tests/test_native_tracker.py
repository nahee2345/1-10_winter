"""Native tracker parity gate on the unchanged Python reference and deterministic masks."""
import sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import cv2,numpy as np
from directional_tracker import trace
from native_tracker import NativeTracker
from test_tracker_stage28_equivalence import cases
from test_scale_parallel_equivalence import equal

def run():
    cv2.setNumThreads(1)
    tracker=NativeTracker();a=[];b=[]
    for i,(m,v,r,width) in enumerate(cases()):
        start=time.perf_counter();expected=trace(m,v,r,expected_width=width);a.append((time.perf_counter()-start)*1000)
        start=time.perf_counter();actual=tracker(m,v,r,expected_width=width);b.append((time.perf_counter()-start)*1000)
        # Same component IDs, coordinates, support and path lengths, not only counts.
        try:equal(expected,actual)
        except AssertionError as e:raise AssertionError('native trace case '+str(i)) from e
    print('native_tracker_cases',len(a),'reference_median_ms',float(np.median(a)),'native_median_ms',float(np.median(b)))
if __name__=='__main__':run()
