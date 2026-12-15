"""Compare exact stage26 tracker candidates, including dense and curved masks."""
import sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import numpy as np
from directional_tracker import trace
from reference_tracker_7c0a4eda import trace as baseline
from test_tracker_stage19_equivalence import cases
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
    print("stage27_tracker_cases",len(a),"baseline_median_ms",float(np.median(a)),"optimized_median_ms",float(np.median(b)))
if __name__=="__main__":run()
