"""Same inputs must produce identical serial and parallel outputs."""
import sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import cv2,numpy as np
from scale_pipeline import ScaleProcessor
from ground_bev import GroundBEV
from lens_pipeline import calibration
def equal(a,b):
    if isinstance(a,np.ndarray):
        np.testing.assert_array_equal(a,b)
    elif isinstance(a,dict):
        assert a.keys()==b.keys()
        for k in a:
            if k!='timing':equal(a[k],b[k])
    elif isinstance(a,(list,tuple)):
        assert len(a)==len(b)
        for x,y in zip(a,b):equal(x,y)
    else:assert a==b,(a,b)
def run():
    cv2.setNumThreads(1)
    cv2.cvtColor(np.zeros((8,8,3),np.uint8),cv2.COLOR_BGR2LAB)
    size,K,_=calibration()
    near=GroundBEV(K,size,.28,35,1.,.8,.0025)
    wide=GroundBEV(K,size,.28,35,3.,1.5,.005)
    serial=ScaleProcessor(False);parallel=ScaleProcessor(True)
    a=[];b=[]
    try:
        for seed in range(12):
            rng=np.random.default_rng(seed)
            im=np.full(size[::-1]+(3,),25 if seed%2==0 else 210,np.uint8)
            v=np.full(size[::-1],255,np.uint8)
            for offset in (-380,0,380):
                x=np.linspace(-offset,offset,50)+size[0]/2
                y=np.linspace(size[1]-1,250,50)
                p=np.rint(np.c_[x+20*np.sin(y/100+seed),y]).astype(np.int32)
                col=(235,235,235) if seed%2==0 else (20,20,20)
                cv2.polylines(im,[p],False,col,10+seed)
            cv2.line(im,(150,1199),(650,250),(0,230,230),18)
            if seed%3==0:v[400:600,300:900]=0
            if seed==11:v[:]=0
            im=np.clip(im.astype(np.int16)+rng.integers(-2,3,im.shape,dtype=np.int16),0,255).astype(np.uint8)
            im.setflags(write=False);v.setflags(write=False)
            second=wide if seed%4 else None
            polarity='bright' if seed%2==0 else 'dark'
            t=time.perf_counter();expected=serial.run(near,second,im,v,polarity);a.append((time.perf_counter()-t)*1000)
            t=time.perf_counter();actual=parallel.run(near,second,im,v,polarity);b.append((time.perf_counter()-t)*1000)
            equal(expected,actual)
        import threading
        complete=threading.Event()
        def broken(scale,*args):
            if scale=='near':raise ValueError("injected worker failure")
            time.sleep(.03);complete.set()
        try:parallel.run(near,wide,im,v,'bright',worker=broken)
        except ValueError:assert complete.is_set()
        else:raise AssertionError("worker failure suppressed")
        print("scale_equivalence",len(a),"serial_median_ms",float(np.median(a)),"parallel_median_ms",float(np.median(b)),"join_failure_pass")
    finally:serial.close();parallel.close()
if __name__=='__main__':run()
