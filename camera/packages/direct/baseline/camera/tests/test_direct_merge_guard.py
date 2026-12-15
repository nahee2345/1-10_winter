import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import numpy as np
from direct_merge_guard import MergeGuard,clearance,yellow_points,MAX_K


def path(y=0.,end=1.):
    a=np.column_stack((np.linspace(.12,end,41),np.full(41,y)))
    return dict(points_xy_m=a.tolist(),length_m=end-.12)


def yellow(y):
    return np.column_stack((np.linspace(.25,1.5,126),np.full(126,y)))


class TestMerge(unittest.TestCase):
    def test_clear_unchanged(self):
        g=MergeGuard();self.assertEqual(g.apply(2.,0.,'TRACKING',[path()],[path()],yellow(.45),1,None),(2.,0.,'TRACKING'))
    def test_approach_slow_and_bounded(self):
        g=MergeGuard();v,w,state=g.apply(2.,0.,'TRACKING',[path()],[path()],yellow(.155),1,None)
        self.assertLess(v,2.);self.assertLessEqual(abs(w),v*MAX_K+1e-9);self.assertGreater(v,0.)
    def test_overlap_stop(self):
        g=MergeGuard();p=np.column_stack((np.linspace(.25,.35,20),np.zeros(20)))
        self.assertEqual(g.apply(1.,0.,'TRACKING',[path()],[path()],p,1,None),(0.,0.,'YELLOW_PATH_UNSAFE'))
    def test_no_stale_or_ambiguous_recovery(self):
        g=MergeGuard();g.apply(1.,0.,'TRACKING',[path()],[path()],yellow(.45),1,None)
        self.assertEqual(g.apply(0.,0.,'CENTRAL_PATH_UNCERTAIN',[],[path(),path(.03)],yellow(.45),20_000_001,0.)[:2],(0.,0.))
        self.assertEqual(g.apply(0.,0.,'CENTRAL_PATH_UNCERTAIN',[],[path()],yellow(.45),600_000_001,0.)[:2],(0.,0.))
    def test_current_short_recovery(self):
        g=MergeGuard();g.apply(1.,0.,'TRACKING',[path()],[path()],yellow(.45),1,None)
        v,w,s=g.apply(0.,0.,'LOOKAHEAD_NOT_OBSERVED',[],[path(end=.5)],yellow(.45),20_000_001,0.)
        self.assertEqual(s,'RECOVERING_WIDE');self.assertGreater(v,0.);self.assertLessEqual(v,.30)
    def test_unobserved_recovery_stops(self):
        g=MergeGuard();self.assertEqual(g.apply(.3,0.,'RECOVERING_WIDE',[],[path()],np.empty((0,2)),1,0.),(0.,0.,'YELLOW_PATH_UNSAFE'))
    def test_mask_occupancy(self):
        mask=np.zeros((400,640),np.uint8);mask[200,300]=255
        self.assertEqual(len(yellow_points(mask,.0025)),1)
        self.assertGreater(clearance(yellow(.45),0.,.5),.1)

if __name__=='__main__':unittest.main()
