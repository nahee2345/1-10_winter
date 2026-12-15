"""Independent CPU parity for cropped foreground packing and original iteration cap."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import cv2,numpy as np
from lane_topology import thin,_thin_component
from topology_packing import cropped_pair

def run():
    count=0
    for h,w in ((1,1),(3,5),(17,31),(97,129),(400,640),(600,600)):
        for seed in range(12):
            rng=np.random.default_rng(seed)
            a=np.zeros((h,w),np.uint8);b=np.zeros_like(a)
            if seed==1:a[:,0]=255
            elif seed==2:b[0,:]=255
            elif seed>=3:
                for image in (a,b):
                    for _ in range(3):
                        x=int(rng.integers(w));y=int(rng.integers(h))
                        cv2.line(image,(x,y),(min(w-1,x+w//5),min(h-1,y+h//3)),255,1+seed%6)
                if seed==4:b.fill(0)
            calls=[]
            def core(mask,limit):
                assert limit==max(h,w)
                calls.append(mask.shape)
                return _thin_component(mask,limit)
            result=cropped_pair(a,b,core)
            np.testing.assert_array_equal(result[0],thin(a))
            np.testing.assert_array_equal(result[1],thin(b))
            assert len(calls)==int(bool(a.any() or b.any()))
            count+=1
    print('cropped topology packing CPU parity cases',count)
if __name__=='__main__':run()
