"""Compare stage19 tracker with exact stage18 reference, preserving candidate coordinates."""
import sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import numpy as np,cv2
from directional_tracker import trace
from reference_tracker_e2448850 import trace as baseline
from test_tracker_equivalence import cases as original_cases

def cases():
    yield from original_cases()
    for h,w,r in ((400,640,.0025),(600,600,.005)):
        for seed in range(6):
            rng=np.random.default_rng(seed)
            m=np.zeros((h,w),np.uint8);v=np.full_like(m,255)
            for x in np.linspace(20,w-20,8).astype(int):
                cv2.line(m,(int(x),h-1),(int(x+rng.integers(-12,13)),10),255,max(1,round(.03/r)))
            if seed%2==0:v[h//3:h//3+12,w//4:3*w//4]=0
            for _ in range(20):
                x,y=rng.integers(0,w),rng.integers(0,h)
                cv2.circle(m,(int(x),int(y)),2,255,-1)
            yield m,v,r,.03
def run():
    a=[];b=[]
    for idx,(m,v,r,width) in enumerate(cases()):
        t=time.perf_counter();expected=baseline(m,v,r,expected_width=width);a.append((time.perf_counter()-t)*1e3)
        t=time.perf_counter();actual=trace(m,v,r,expected_width=width);b.append((time.perf_counter()-t)*1e3)
        assert expected["state"]==actual["state"] and expected["unanchored_components"]==actual["unanchored_components"],idx
        assert len(expected["paths"])==len(actual["paths"]),idx
        for p,q in zip(expected["paths"],actual["paths"]):
            assert p["component"]==q["component"] and p["state"]==q["state"] and p["termination"]==q["termination"],idx
            np.testing.assert_allclose(p["points_xy_m"],q["points_xy_m"],atol=1e-12,rtol=0)
    print("stage19_cases",len(a),"baseline_median_ms",float(np.median(a)),"optimized_median_ms",float(np.median(b)),"baseline_p95_ms",float(np.percentile(a,95)),"optimized_p95_ms",float(np.percentile(b,95)))
if __name__=="__main__":run()
