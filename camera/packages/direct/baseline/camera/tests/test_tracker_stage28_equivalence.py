"""Compare grid neighbourhood search with frozen stage27 KD-tree tracker."""
import sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import numpy as np,cv2
from directional_tracker import trace
from reference_tracker_2fe4a7ab import trace as baseline
from test_tracker_stage19_equivalence import cases as existing_cases
def cases():
    yield from existing_cases()
    for h,w,r in ((400,640,.0025),(600,600,.005)):
        for seed in range(6):
            rng=np.random.default_rng(seed)
            m=np.zeros((h,w),np.uint8);v=np.full_like(m,255)
            width=.05 if seed%2 else .03
            for off in (-.45,0,.45):
                a=np.linspace(0,1,180)
                x=w/2-off/r+np.sin(a*5+seed)*.14/r
                y=(h-1)*(1-a)
                cv2.polylines(m,[np.rint(np.c_[x,y]).astype(np.int32)],False,255,max(1,round(width/r)))
            if seed%3==0:v[h//3:h//3+10,w//3:2*w//3]=0
            for _ in range(20):
                x,y=rng.integers(0,w),rng.integers(0,h)
                cv2.circle(m,(int(x),int(y)),2,255,-1)
            yield m,v,r,width
def run():
    a=[];b=[]
    for i,(m,v,r,width) in enumerate(cases()):
        t=time.perf_counter();expected=baseline(m,v,r,expected_width=width);a.append((time.perf_counter()-t)*1000)
        t=time.perf_counter();actual=trace(m,v,r,expected_width=width);b.append((time.perf_counter()-t)*1000)
        assert expected["state"]==actual["state"] and expected["unanchored_components"]==actual["unanchored_components"],i
        assert len(expected["paths"])==len(actual["paths"]),i
        for p,q in zip(expected["paths"],actual["paths"]):
            assert p["component"]==q["component"] and p["state"]==q["state"] and p["termination"]==q["termination"],i
            np.testing.assert_allclose(p["points_xy_m"],q["points_xy_m"],rtol=0,atol=1e-12)
    print("stage28_tracker_cases",len(a),"baseline_median_ms",float(np.median(a)),"optimized_median_ms",float(np.median(b)),"baseline_p95_ms",float(np.percentile(a,95)),"optimized_p95_ms",float(np.percentile(b,95)))
if __name__=="__main__":run()
