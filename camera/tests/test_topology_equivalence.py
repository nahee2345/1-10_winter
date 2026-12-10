"""Exact skeleton and junction equivalence to frozen stage17 implementation."""
import sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import numpy as np,cv2
from lane_topology import thin,inspect
from reference_topology_2fa901a9 import thin as old_thin,inspect as old_inspect

def cases():
    for h,w,res in [(400,640,.0025),(600,600,.005)]:
        for seed in range(12):
            rng=np.random.default_rng(seed)
            m=np.zeros((h,w),np.uint8);v=np.full_like(m,255)
            width=max(2,round(.03/res))
            if seed!=0:
                for off in (-w//4,0,w//4):
                    y=np.linspace(0,h-1,180)
                    x=w/2+off+(.08*w if seed%2 else 0)*np.sin(y/h*4+seed)
                    cv2.polylines(m,[np.rint(np.c_[x,y]).astype(np.int32)],False,255,width)
                if seed%3==0:
                    cv2.line(m,(w//2,h//2),(3*w//4,h//4),255,width)
                if seed%4==0:v[h//3:h//3+15]=0
                if seed%5==0:cv2.rectangle(m,(0,0),(w//6,h//6),255,-1)
                if seed%7==0:
                    for _ in range(25):
                        x,y=rng.integers(0,w),rng.integers(0,h)
                        cv2.circle(m,(int(x),int(y)),2,255,-1)
            yield m,v,res

def run():
    a=[];b=[]
    for idx,(m,v,res) in enumerate(cases()):
        masked=(m>0)&(v==255)
        np.testing.assert_array_equal(thin(masked),old_thin(masked),err_msg=str(idx))
        t=time.perf_counter();q=old_inspect(m,v,res);a.append((time.perf_counter()-t)*1000)
        t=time.perf_counter();p=inspect(m,v,res);b.append((time.perf_counter()-t)*1000)
        assert p==q,idx
    print("cases",len(a),"baseline_median_ms",float(np.median(a)),"optimized_median_ms",float(np.median(b)),"baseline_p95_ms",float(np.percentile(a,95)),"optimized_p95_ms",float(np.percentile(b,95)))
if __name__=="__main__":run()
