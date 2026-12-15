import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import numpy as np
from merge_seed import central_seed

def masks(central=True,ambiguous=False):
    res=.0025;h,w=400,640
    mask=np.zeros((h,w),np.uint8);valid=np.full_like(mask,255)
    for row in range(h):
        x=(h-row-.5)*res
        ys=[.36-.16*x]
        if central and x>=.27:ys.append(.22*(x-.285))
        if ambiguous and x>=.27:ys=[-.04,.04]
        for y in ys:
            c=int(w/2-y/res);mask[row,c-6:c+6]=255
    valid[292:,256:384]=0
    return mask,valid,res
class TestSeed(unittest.TestCase):
    def test_central_branch(self):
        m,v,r=masks();p=central_seed(m,v,r,0.)
        self.assertIsNotNone(p);self.assertLess(abs(p['anchor_y_m']),.02)
        self.assertGreater(p['length_m'],.25)
    def test_adjacent_only(self):
        m,v,r=masks(False);self.assertIsNone(central_seed(m,v,r,0.))
    def test_ambiguous(self):
        m,v,r=masks(ambiguous=True);self.assertIsNone(central_seed(m,v,r,0.))
    def test_no_anchor(self):
        m,v,r=masks();self.assertIsNone(central_seed(m,v,r,None))
    def test_invalid_pixels(self):
        m,v,r=masks();self.assertIsNone(central_seed(m,np.zeros_like(v),r,0.))
if __name__=='__main__':unittest.main()
