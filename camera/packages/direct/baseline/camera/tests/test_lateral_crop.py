import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import cv2,numpy as np
from stripe_detector import detect
def run():
    im=np.full((400,600,3),30,np.uint8);v=np.full(im.shape[:2],255,np.uint8)
    im[:,297:303]=220;im[:,-2:]=220
    d=detect(im,v,.005)
    assert d["center_raw"][:,-2:].any()
    assert not d["center"][:,-4:].any()
    assert d["center"][:,297:303].any()
    print("lateral crop artifact rejected; raw and interior stripe preserved")
if __name__=="__main__":run()
