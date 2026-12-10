"""Exact recovery hypothesis regression vs frozen stage30."""
import sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import numpy as np
from lane_recovery import recover
from reference_recovery_7b2919e8 import recover as baseline
def path(y,x0,x1,amp,phase):
    x=np.linspace(x0,x1,max(8,round((x1-x0)/.005)))
    f=y+amp*np.sin(2*x+phase)
    deriv=2*amp*np.cos(2*x+phase)
    k=-4*amp*np.sin(2*x+phase)/(1+deriv**2)**1.5
    return {"geometry":dict(points_xy_m=np.c_[x,f].tolist(),heading_rad=np.arctan(deriv).tolist(),curvature_inv_m=k.tolist())}
def run():
    a=[];b=[]
    for seed in range(48):
        rng=np.random.default_rng(seed)
        res=.0025 if seed%2 else .005
        valid=np.full((400,640) if seed%2 else (600,600),255,np.uint8)
        if seed%3==0:valid[100:160,150:350]=0
        if seed%11==0:valid[:]=0
        end=1. if seed%2 else 2.8
        amp=.01*(seed%9);phase=seed*.2
        white=[path(y,.12,end,amp,phase) for y in (-.45,0,.45) if rng.random()>.25]
        yellow=[path(y,.18,end-.05,amp,phase) for y in (-.65,.65) if rng.random()>.15]
        if seed%7==0:yellow.append(path(.9,.35,end-.1,.12,phase))
        if seed%13==0:white.append({"geometry":None})
        state=('UNKNOWN','STABLE','TRANSITION')[seed%3]
        t=time.perf_counter();expected=baseline(white,yellow,valid,res,state);a.append((time.perf_counter()-t)*1000)
        t=time.perf_counter();actual=recover(white,yellow,valid,res,state);b.append((time.perf_counter()-t)*1000)
        assert actual==expected,seed
    print("stage31_recovery_cases",len(a),"baseline_median_ms",float(np.median(a)),"optimized_median_ms",float(np.median(b)))
if __name__=="__main__":run()
