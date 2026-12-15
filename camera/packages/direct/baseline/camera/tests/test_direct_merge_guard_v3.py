import unittest
import numpy as np
from direct_merge_guard_v3 import MergeGuard,profile,arc,MAX_K,MARGIN,LIMIT,X_MIN,X_MAX,HALF_WIDTH,observed_points


def path(y=0.,end=1.):
    a=np.column_stack((np.linspace(.12,end,81),np.full(81,y)))
    return dict(points_xy_m=a.tolist(),length_m=end-.12)


def yellow(y):
    return np.column_stack((np.linspace(.25,1.5,126),np.full(126,y)))


class TestV2(unittest.TestCase):
    def test_clear_preserved(self):
        g=MergeGuard();self.assertEqual(g.apply(2.,0.,'TRACKING',[path()],[path()],yellow(.45),1,None),(2.,0.,'TRACKING'))
    def test_steer_away_both_sides(self):
        for side in (-1,1):
            g=MergeGuard();v,w,state=g.apply(2.,0.,'TRACKING',[path()],[path()],yellow(side*.18),1,None)
            self.assertGreater(v,0.);self.assertLess(v,2.);self.assertLess(side*w,0.);self.assertLessEqual(abs(w),v*MAX_K);self.assertEqual(g.adjusted,1)
    def test_overlap_stops(self):
        g=MergeGuard();p=np.column_stack((np.linspace(.25,.35,20),np.zeros(20)))
        self.assertEqual(g.apply(1.,0.,'TRACKING',[path()],[path()],p,1,None),(0.,0.,'YELLOW_PATH_UNSAFE'))
    def test_ambiguous_no_offset(self):
        g=MergeGuard();v,w,_=g.apply(2.,0.,'TRACKING',[path(),path(.01)],[path(),path(.01)],yellow(.18),1,None)
        self.assertLess(v,2.);self.assertEqual(w,0.);self.assertEqual(g.adjusted,0)
    def test_recovery(self):
        g=MergeGuard();g.apply(1.,0.,'TRACKING',[path()],[path()],yellow(.45),1,None)
        v,w,s=g.apply(0.,0.,'LOOKAHEAD_NOT_OBSERVED',[],[path(end=.5)],yellow(.45),20_000_001,0.)
        self.assertEqual(s,'RECOVERING_WIDE');self.assertGreater(v,0.);self.assertLessEqual(v,.30)
        self.assertEqual(g.apply(0.,0.,'CENTRAL_PATH_UNCERTAIN',[],[path(),path(.03)],yellow(.45),30_000_001,0.)[:2],(0.,0.))
        self.assertEqual(g.apply(0.,0.,'CENTRAL_PATH_UNCERTAIN',[],[path()],yellow(.45),600_000_001,0.)[:2],(0.,0.))
    def test_unobserved_recovery_stops(self):
        g=MergeGuard();self.assertEqual(g.apply(.3,0.,'RECOVERING_WIDE',[],[path()],np.empty((0,2)),1,0.),(0.,0.,'YELLOW_PATH_UNSAFE'))
    def test_pruning_equivalence(self):
        rng=np.random.default_rng(42);p=rng.uniform([-.3,-1.],[2.,1.],(1500,2))
        for k in (-MAX_K,-.8,0.,.8,MAX_K):
            actual,s=profile(p,k,.85);xy=arc(k,s);t=k*s
            dx=p[None,:,0]-xy[:,0,None];dy=p[None,:,1]-xy[:,1,None]
            u=np.cos(t)[:,None]*dx+np.sin(t)[:,None]*dy;v=-np.sin(t)[:,None]*dx+np.cos(t)[:,None]*dy
            du=np.maximum(X_MIN-u,u-X_MAX);dv=np.abs(v)-HALF_WIDTH
            expected=np.minimum(LIMIT,(np.hypot(np.maximum(du,0),np.maximum(dv,0))+np.minimum(np.maximum(du,dv),0)).min(axis=1)-MARGIN)
            np.testing.assert_allclose(actual,expected,atol=1e-12,rtol=0)
    def test_self_occluded_guide(self):
        # .27m camera-ground self exclusion + .1285m rear-axle offset.
        for side in (-1,1):
            a=np.column_stack((np.linspace(.285,1.,61),np.zeros(61)))
            p=dict(points_xy_m=a.tolist(),length_m=.715)
            g=MergeGuard();v,w,_=g.apply(2.,0.,'TRACKING',[p],[p],yellow(side*.18),1,None)
            self.assertGreater(g.candidates,0);self.assertEqual(g.no_guide_frames,0)
            self.assertGreater(v,0.);self.assertLess(side*w,0.)
    def test_no_support_not_extrapolated(self):
        from direct_merge_guard_v3 import path_error
        a=np.column_stack((np.linspace(.75,.95,20),np.zeros(20)))
        self.assertTrue(np.isinf(path_error(a,0.,.4)))
    def test_wide_overlap_not_discarded(self):
        a=np.zeros((400,640),np.uint8);b=np.zeros((700,600),np.uint8);b[650,300]=255
        self.assertEqual(len(observed_points([{'result':{'yellow':a}},{'result':{'yellow':b}}],.0025,.005)),1)

if __name__=='__main__':unittest.main()
