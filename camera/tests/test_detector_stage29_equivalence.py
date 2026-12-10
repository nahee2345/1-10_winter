"""Stage29 detector regression against frozen stage28 implementation."""
import sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import numpy as np,cv2
from stripe_detector import detect
from reference_detector_6ad5f2d7 import detect as baseline
def run():
    cv2.setNumThreads(1)
    a=[];b=[]
    for h,w,r in ((400,640,.0025),(600,600,.005)):
        for seed in range(24):
            rng=np.random.default_rng(seed)
            polarity="dark" if seed%2 else "bright"
            floor=20+seed*2 if polarity=="bright" else 210-seed*2
            stripe=(230,230,230) if polarity=="bright" else (20,20,20)
            im=np.full((h,w,3),floor,np.uint8);v=np.full((h,w),255,np.uint8)
            for off in (-.45,0,.45):
                t=np.linspace(0,1,120)
                x=w/2-off/r+np.sin(t*5+seed)*.08/r
                y=(h-1)*(1-t)
                cv2.polylines(im,[np.rint(np.c_[x,y]).astype(np.int32)],False,stripe,max(1,round(.03/r)))
            cv2.line(im,(2,0),(2,h-1),(0,230,230),max(1,round(.05/r)))
            cv2.line(im,(w-30,0),(w-30,h-1),(0,230,230),max(1,round(.05/r)))
            if seed%3==0:cv2.rectangle(im,(w//3,h//3),(w//2,h//2),(255,255,255),5)
            if seed%4==0:v[0:h//3,:]=0
            if seed==23:v[:]=0
            im=np.clip(im.astype(np.int16)+rng.integers(-4,5,im.shape,dtype=np.int16),0,255).astype(np.uint8)
            t=time.perf_counter();expected=baseline(im,v,r,polarity);a.append((time.perf_counter()-t)*1000)
            t=time.perf_counter();actual=detect(im,v,r,polarity);b.append((time.perf_counter()-t)*1000)
            for k in ("center_raw","yellow_raw","center","yellow"):
                np.testing.assert_array_equal(expected[k],actual[k],err_msg=f"{seed} {k}")
            assert expected["quality"]==actual["quality"],(seed,expected["quality"],actual["quality"])
    print("stage29_detector_cases",len(a),"baseline_median_ms",float(np.median(a)),"optimized_median_ms",float(np.median(b)))
if __name__=="__main__":run()
