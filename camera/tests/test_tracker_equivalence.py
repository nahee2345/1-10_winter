"""Compare optimized tracker with frozen 52926fc9 implementation, same masks."""
import sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import numpy as np,cv2
from directional_tracker import trace
from reference_tracker_52926fc9 import trace as baseline

def cases():
    for res,h,w in ((.0025,400,640),(.005,600,600)):
        for seed in range(10):
            rng=np.random.default_rng(seed);mask=np.zeros((h,w),np.uint8)
            valid=np.full_like(mask,255)
            for offset in (-.45,0,.45):
                x=np.linspace(.015,h*res-.02,400)
                y=offset+.08*np.sin(3*x+seed*.4)
                pix=np.rint(np.column_stack((w/2-.5-y/res,h-.5-x/res))).astype(np.int32)
                cv2.polylines(mask,[pix],False,255,max(1,round(.03/res)))
            if seed%3==0:valid[h//3:h//3+12,w//3:2*w//3]=0
            if seed%4==0:cv2.circle(mask,(20,50),8,255,-1)
            yield mask,valid,res,.03
        mask=np.zeros((h,w),np.uint8)
        theta=np.linspace(0,np.deg2rad(100),300)
        for sign in (-1,1):
            mask.fill(0)
            x=np.r_[np.linspace(.015,.15,20),.15+.5*np.sin(theta)]
            y=np.r_[np.zeros(20),sign*.5*(1-np.cos(theta))]
            pix=np.rint(np.column_stack((w/2-.5-y/res,h-.5-x/res))).astype(np.int32)
            cv2.polylines(mask,[pix],False,255,max(1,round(.05/res)))
            yield mask.copy(),np.full_like(mask,255),res,.05

def run():
    a=[];b=[]
    for idx,(m,v,r,width) in enumerate(cases()):
        start=time.perf_counter();expected=baseline(m,v,r,expected_width=width);a.append((time.perf_counter()-start)*1e3)
        start=time.perf_counter();actual=trace(m,v,r,expected_width=width);b.append((time.perf_counter()-start)*1e3)
        assert expected["state"]==actual["state"] and expected["unanchored_components"]==actual["unanchored_components"],idx
        assert len(expected["paths"])==len(actual["paths"]),idx
        for p,q in zip(expected["paths"],actual["paths"]):
            assert p["component"]==q["component"] and p["state"]==q["state"] and p["termination"]==q["termination"],idx
            np.testing.assert_allclose(p["points_xy_m"],q["points_xy_m"],atol=1e-12,rtol=0)
    print("cases",len(a),"baseline_median_ms",float(np.median(a)),"optimized_median_ms",float(np.median(b)),"baseline_p95_ms",float(np.percentile(a,95)),"optimized_p95_ms",float(np.percentile(b,95)))
if __name__=="__main__":run()
