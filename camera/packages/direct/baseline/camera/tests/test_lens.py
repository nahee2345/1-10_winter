import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import cv2
import numpy as np
from lens_pipeline import Lens

def test_roundtrip():
    for profile in ("mild","nominal","strong"):
        lens=Lens(profile)
        w,h=lens.size
        image=np.zeros((h,w),np.uint8)
        for x in range(100,w,100): cv2.line(image,(x,0),(x,h-1),255,5)
        for y in range(100,h,100): cv2.line(image,(0,y),(w-1,y),255,5)
        raw=lens.inject(image);rect=lens.rectify(raw)
        valid=cv2.erode((lens.rect_valid==255).astype(np.uint8),np.ones((5,5),np.uint8)).astype(bool)
        assert valid.mean()>0.35
        before=np.abs(raw.astype(float)-image)[valid].mean()
        after=np.abs(rect.astype(float)-image)[valid].mean()
        print(profile,"valid_fraction",valid.mean(),"raw_mae",before,"rect_mae",after)
        assert before>2 and after<before*0.5
if __name__=="__main__":test_roundtrip()
