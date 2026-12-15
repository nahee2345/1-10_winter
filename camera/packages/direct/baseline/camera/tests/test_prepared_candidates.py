"""CPU-only regression for prepared candidate consumption (not a CUDA test)."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import cv2,numpy as np
from cuda_projection import PreparedBEV
from stripe_detector import detect
from scale_pipeline import analyse_scale
from test_scale_parallel_equivalence import equal

def run():
    cv2.setNumThreads(1)
    for polarity in ('bright','dark'):
        im=np.full((400,640,3),25 if polarity=='bright' else 220,np.uint8)
        cv2.line(im,(320,399),(300,0),(230,230,230) if polarity=='bright' else (20,20,20),12)
        cv2.line(im,(80,399),(100,0),(0,230,230),20)
        v=np.full(im.shape[:2],255,np.uint8);v[:20]=0
        r=detect(im,v,.0025,polarity)
        gray=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY)
        a=PreparedBEV(.0025,im,v)
        b=PreparedBEV(.0025,im,v,(r['center_raw'],r['yellow_raw'],gray))
        def forbidden(*args):raise AssertionError('prepared candidates recomputed')
        equal(analyse_scale('near',a,None,None,polarity),analyse_scale('near',b,None,None,polarity,detector=forbidden))
    print('prepared candidate CPU parity PASS')
if __name__=='__main__':run()
