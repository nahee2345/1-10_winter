import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import cv2,numpy as np
from stripe_detector import detect

def test():
    r=.005
    for floor,line,polarity in [(20,100,"bright"),(45,220,"bright"),(130,250,"bright"),(220,35,"dark")]:
        im=np.full((400,300,3),floor,np.uint8)
        im[:,147:153]=line
        im[:,30:40]=(10, min(240,max(90,floor+60)),min(255,max(130,floor+80)))
        im[180:220,210:250]=line
        im[:140]=(im[:140].astype(float)*.55).astype(np.uint8)
        valid=np.full(im.shape[:2],255,np.uint8);valid[-20:]=0
        d=detect(im,valid,r,polarity)
        assert np.mean(d["center"][30:350,148:152]>0)>.85,(floor,d["quality"])
        assert not d["center"][185:215,215:245].any()
        assert not d["center"][-20:].any() and not d["yellow"][-20:].any()
        print(floor,polarity,d["quality"])
    im=np.zeros((100,100,3),np.uint8);v=np.full((100,100),255,np.uint8)
    assert detect(im,v,r)["quality"]["state"]=="NO_CANDIDATES"
if __name__=="__main__":test()
