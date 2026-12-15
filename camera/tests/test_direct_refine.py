import math,sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import numpy as np
from yellow_envelope_control import clearance,YellowGuard
from stage71_camera_control import straight_curvature,straight_error_cap,straight_predictive_cap,MAX_SPEED
from stage60_camera_control import MAX_K
from direct_receiver_fps import input_metrics

def line(y,x0=.2,x1=1.2):
    x=np.linspace(x0,x1,101)
    return np.column_stack((x,np.full_like(x,y)))

class RefineTests(unittest.TestCase):
    def test_clearance_pruning_exact_below_cap(self):
        rng=np.random.default_rng(42)
        p=rng.uniform([-.3,-1.],[2.,1.],(1200,2))
        for k in (-MAX_K,-.9,0.,.9,MAX_K):
            for horizon in (.25,.4,.8):
                self.assertAlmostEqual(clearance(p,k,horizon,cap=.12,step=.04),
                                       min(.12,clearance(p,k,horizon,step=.04)),places=12)
    def test_far_points(self):
        self.assertEqual(clearance(line(.8),0.,.4,cap=.12,step=.04),.12)
    def test_clear_command(self):
        g=YellowGuard(refine=True)
        self.assertEqual(g.apply(2.,0.,'TRACKING',np.vstack((line(.225),line(-.225)))),(2.,0.,'TRACKING'))
    def test_both_sides_correction(self):
        for side in (-1,1):
            g=YellowGuard(refine=True)
            v,w,state=g.apply(1.5,0.,'TRACKING',line(side*.15,.65,1.2))
            self.assertEqual(state,'TRACKING');self.assertGreater(v,0.)
            self.assertLess(side*w,0.);self.assertLessEqual(abs(w),v*MAX_K)
    def test_overlap_stop(self):
        g=YellowGuard(refine=True)
        self.assertEqual(g.apply(1.,0.,'TRACKING',line(.05,.20,.30)),(0.,0.,'YELLOW_PATH_UNSAFE'))
    def test_heading_damping(self):
        for sign in (-1,1):
            a=straight_curvature(0.,sign*.05,1.2)
            b=straight_curvature(0.,sign*.05,1.2,True)
            self.assertGreater(abs(b),abs(a));self.assertGreater(sign*b,0.)
        self.assertEqual(straight_curvature(.02,0.,1.2,True),straight_curvature(.02,0.,1.2))
        self.assertLessEqual(abs(straight_curvature(.2,.8,.1,True)),MAX_K)
    def test_r2_keeps_r1_near_center(self):
        for off in (-.015,-.005,0.,.005,.015):
            for h in (-.05,0.,.05):
                self.assertEqual(straight_curvature(off,h,1.2,2),straight_curvature(off,h,1.2,True))
    def test_r2_restoring_and_damping_symmetric(self):
        for sign in (-1,1):
            self.assertGreater(abs(straight_curvature(sign*.04,0.,1.2,2)),
                               abs(straight_curvature(sign*.04,0.,1.2,1)))
            self.assertGreater(abs(straight_curvature(sign*.04,sign*.05,1.2,2)),
                               abs(straight_curvature(sign*.04,sign*.05,1.2,1)))
        self.assertAlmostEqual(straight_curvature(-.04,-.05,1.2,2),-straight_curvature(.04,.05,1.2,2))
        self.assertLessEqual(abs(straight_curvature(.2,.8,.1,2)),MAX_K)
    def test_r2_cap_monotonic(self):
        for sign in (-1,1):
            caps=[straight_error_cap(sign*off,0.) for off in np.linspace(0.,.06,100)]
            self.assertEqual(caps[0],MAX_SPEED)
            self.assertTrue(all(b<=a+1e-12 for a,b in zip(caps,caps[1:])))
            self.assertAlmostEqual(caps[-1],6.5/3.6)
            self.assertAlmostEqual(straight_error_cap(0.,sign*math.radians(5)),6.5/3.6)
    def test_r3_replay_early_cap(self):
        # Actual R2 diagnostic camera observations, not a dynamic replay.
        # Frame 7410: command 11km/h and error still below R2 trigger.
        off=.021981422682709462;heading=.04311608787002543
        self.assertEqual(straight_error_cap(off,heading),MAX_SPEED)
        cap,pred=straight_predictive_cap(off,heading,MAX_SPEED)
        self.assertGreater(pred,.045)
        self.assertAlmostEqual(cap,6.5/3.6)
        self.assertEqual(straight_predictive_cap(-off,-heading,MAX_SPEED),(cap,pred))
    def test_r3_preserves_center_and_converging(self):
        self.assertEqual(straight_predictive_cap(.005,.005,MAX_SPEED)[0],MAX_SPEED)
        self.assertEqual(straight_predictive_cap(.019,-.04,MAX_SPEED)[0],straight_error_cap(.019,-.04))
        for off in (-.08,-.02,0.,.02,.08):
            for h in (-.15,0.,.15):
                for v in (0.,1.,MAX_SPEED):
                    c,_=straight_predictive_cap(off,h,v)
                    self.assertLessEqual(c,straight_error_cap(off,h))
                    self.assertGreaterEqual(c,6.5/3.6-1e-12)
                self.assertEqual(straight_curvature(off,h,1.2,3),straight_curvature(off,h,1.2,2))
    def test_receiver_sequence_span(self):
        r=input_metrics((1,1000000000,1000000000),(61,2000000000,2000000000))
        self.assertEqual(r['input_fps_wall'],60.);self.assertEqual(r['input_fps_status'],'PASS')
        r=input_metrics((1,1000000000,1000000000),(61,2200000000,2000000000))
        self.assertEqual(r['input_fps_wall'],50.);self.assertEqual(r['input_fps_sim'],60.)
        self.assertEqual(r['input_fps_status'],'FAIL')
        self.assertEqual(input_metrics(None,None)['input_fps_status'],'FAIL')

if __name__=='__main__':unittest.main()
