"""Exact stage25 topology regression, including all local neighbourhood patterns."""
import sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import cv2,numpy as np
from lane_topology import thin,inspect,_DELETE_LUT,_NEIGHBOR_KERNEL
from reference_topology_44b6186a import thin as baseline_thin,inspect as baseline
from test_topology_equivalence import cases as existing_cases

def cases():
    yield from existing_cases()
    for seed in range(24):
        rng=np.random.default_rng(seed);h,w=96,128
        m=(rng.random((h,w))<(.05+.025*(seed%16))).astype(np.uint8)*255
        v=np.full_like(m,255)
        if seed%3==0:v[20:30,30:100]=0
        if seed%4==0:cv2.rectangle(m,(20,20),(70,60),255,-1)
        yield m,v,.005

def run():
    for code in range(256):
        p=[(code>>j)&1 for j in range(8)]
        a=np.array([[p[7],p[0],p[1]],[p[6],1,p[2]],[p[5],p[4],p[3]]],np.uint8)
        assert int(cv2.filter2D(a,cv2.CV_8U,_NEIGHBOR_KERNEL)[1,1])==code
        n=sum(p);t=sum(p[j]==0 and p[(j+1)%8]==1 for j in range(8))
        for phase in (0,1):
            extra=(p[0]*p[2]*p[4]==0 and p[2]*p[4]*p[6]==0) if phase==0 else (p[0]*p[2]*p[6]==0 and p[0]*p[4]*p[6]==0)
            assert int(_DELETE_LUT[phase][code])==int(2<=n<=6 and t==1 and extra)
    a=[];b=[]
    for i,(m,v,res) in enumerate(cases()):
        masked=(m>0)&(v==255)
        np.testing.assert_array_equal(thin(masked),baseline_thin(masked),err_msg=str(i))
        t=time.perf_counter();expected=baseline(m,v,res);a.append((time.perf_counter()-t)*1000)
        t=time.perf_counter();actual=inspect(m,v,res);b.append((time.perf_counter()-t)*1000)
        assert expected==actual,i
    print("stage26_topology_cases",len(a),"local_patterns",512,"baseline_median_ms",float(np.median(a)),"optimized_median_ms",float(np.median(b)),"baseline_p95_ms",float(np.percentile(a,95)),"optimized_p95_ms",float(np.percentile(b,95)))
if __name__=="__main__":run()
