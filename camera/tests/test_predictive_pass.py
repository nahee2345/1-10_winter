"""Synthetic prediction and integration checks, not a physics or FPS test."""
import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from predictive_pass import Predictor, MAX_V, pass_time, headway
from c1_follow_guard import C1FollowGuard
from c1_tracking import ScanFrame, Cluster
from c1_core import FRONT_EXTENT
from single_target_overtake_trial import SingleTargetOvertakeTrial


class Predictions(unittest.TestCase):
    def setUp(self):
        self.p = Predictor()
        self.g = C1FollowGuard()
        self.g.valid = True
        self.x = np.linspace(.30, 6., 180)
        self.a = np.column_stack((self.x,self.x*0))
        self.wide = [dict(points_xy_m=self.a+[-.1285,y]) for y in (0.,.45)]
        self.yellow = np.vstack([self.a+[0.,y] for y in (-.225,.675)])
        self.t = SingleTargetOvertakeTrial(10, early_pass=True)
        self.t.predictor = self.p

    def frame(self,i,gap=1.0,ego=.8,extra=(),age=.03,preview=6.,curve=None,merge=None):
        stamp = 1_000_000_000+i*100_000_000
        if i==0:
            self.p.ego = ego
        clusters = tuple(Cluster(tuple((x,y+d) for d in np.linspace(-.08,.08,9)))
                         for x,y in [(FRONT_EXTENT+gap,0.),*extra])
        self.g.points = np.array([q for c in clusters for q in c.points])
        self.g.seq = i+1
        self.g.scan_frame = ScanFrame(stamp/1e9,clusters,1.,0.)
        self.p.observe(stamp,self.g,age,.03,ego,0.,self.a,preview,curve,merge)
        return stamp

    def drive(self,i,gap,ego=.8,**kw):
        stamp = self.frame(i,gap,ego,**kw)
        return self.t.update(1.2,0.,'TRACKING',stamp=stamp,wide=self.wide,
                             follow=self.a,yellow=self.yellow,guard=self.g,
                             age=.03,delta=.03,previous_speed=ego)

    def test_speed_and_relative_motion(self):
        for i in range(6):
            self.frame(i,gap=1.5-i*.05,ego=1.5,extra=[(1.5+i*.04,.45)])
        self.assertEqual(len(self.p.objects),2)
        self.assertAlmostEqual(self.p.lead,1.)
        self.assertAlmostEqual(self.p.log(1_500_000_000)[4],.5)
        self.assertAlmostEqual(self.p.objects[1][3],1.9)

    def test_ten_distinct_tracks(self):
        for i in range(6):
            self.frame(i,extra=[(1.+j*.75,.45) for j in range(9)])
        self.assertEqual(len(self.p.objects),10)
        self.assertEqual(len(set(o[0] for o in self.p.objects)),10)
        self.assertTrue(all(o[6] for o in self.p.objects))
        self.assertEqual(len(self.p.log(1_500_000_000)),13)

    def test_speed_limit(self):
        for i in range(6):
            self.drive(i,1.,ego=MAX_V)
        self.assertFalse(self.p.allowed)
        self.assertEqual(self.p.reason,'FOLLOW_SPEED_LIMIT')
        self.assertEqual(self.t.started,0)
        self.assertIsNone(pass_time(1.,1.,MAX_V))
        self.assertGreater(pass_time(1.,1.,10/3.6),pass_time(1.,1.,3/3.6))

    def test_early_open_then_change(self):
        for i in range(5):
            v,w,_ = self.drive(i,.53)
        self.assertEqual(self.t.reason,'GAP_OPEN_FOR_OVERTAKE')
        self.assertLess(v,.8)
        self.assertEqual(w,0.)
        for i in range(5,16):
            self.drive(i,.53+.05*(i-4),ego=.3)
            if self.t.phase=='CHANGING':
                break
        self.assertEqual(self.t.phase,'CHANGING')
        self.assertEqual(self.p.counts['entries'],1)
        self.assertIsNotNone(self.p.origin)
        self.assertLess(i*.1,3.)

    def test_deadline_no_forced_pass(self):
        for i in range(31):
            self.drive(i,.53,extra=[(1.,.45)])
        self.assertEqual(self.p.reason,'FOLLOW_DEADLINE')
        self.assertEqual(self.t.started,0)
        self.assertEqual(self.t.gap_open_attempts,0)

    def test_lateral_prediction(self):
        for i in range(5):
            self.frame(i,extra=[(1.,1.05-.02*i)])
        self.assertTrue(self.p.conflicts((.45,0.)))
        self.assertFalse(self.p.conflicts((-.45,0.)))

    def test_unknown_or_limited_road(self):
        for i in range(4):
            self.frame(i,preview=2.)
        self.assertEqual(self.p.reason,'FOLLOW_SHORT_PREVIEW')
        self.frame(4,curve=1.9)
        self.assertEqual(self.p.reason,'FOLLOW_CURVE_OR_MERGE')
        self.frame(5,merge=3.)
        self.assertFalse(self.p.allowed)

    def test_repeated_scan_loss_and_recovery(self):
        for _ in range(8):
            self.frame(0)
        self.assertFalse(self.p.allowed)
        for i in range(1,5):
            self.frame(i)
        self.assertTrue(self.p.allowed)
        self.frame(5,age=.3)
        self.assertFalse(self.p.allowed)
        self.frame(6)
        self.assertIsNone(self.p.lead)

    def test_dynamic_headway(self):
        self.assertGreater(headway(2.,0.,.1),headway(2.,1.,.1))
        self.assertGreater(headway(2.,1.,.2),headway(2.,1.,.1))
        self.assertGreaterEqual(headway(0.,2.,0.),.1)
        self.frame(0,.04)
        self.assertEqual(self.p.emergencies,1)
        self.assertEqual(self.p.limit(1.,.2),(0.,0.))
        self.frame(1,.5)
        v,w=self.p.limit(2.,.4)
        self.assertLess(v,2.)
        self.assertAlmostEqual(w/v,.2)

    def test_realistic_camera_range(self):
        for i in range(6):
            self.drive(i,1.,3/3.6,preview=3.5)
        self.assertEqual(self.t.phase,'CHANGING')
        self.assertEqual(self.p.reason,'LOCAL_CHANGE_ONLY')
        self.setUp()
        for i in range(6):
            self.drive(i,1.,10/3.6,preview=3.5)
        self.assertEqual(self.t.phase,'FOLLOW')
        self.assertEqual(self.p.reason,'FOLLOW_LONG_PASS_UNOBSERVED')

    def test_crossing_both_lanes(self):
        for i in range(5):
            self.frame(i,extra=[(1.,1.05-.04*i)])
        self.assertTrue(self.p.conflicts((.45,0.)))
        self.assertTrue(self.p.conflicts((-.45,0.)))

    def test_rear_blind_and_original_identity(self):
        for i in range(5):
            self.frame(i)
        self.p.begin((.225,.675),1)
        self.assertFalse(self.p.return_check(False,None))
        self.assertEqual(self.p.return_reason,'HOLD_ORIGINAL_GUIDE_UNKNOWN')
        self.assertFalse(self.p.return_check(True,(-.45,0.)))
        self.assertEqual(self.p.return_reason,'HOLD_PASS_UNCONFIRMED')
        self.p.objects=[(self.p.passed_id,-1.,-.45,.8,0.,-1.4,True)]
        self.assertFalse(self.p.return_check(True,(-.45,0.)))
        self.assertEqual(self.p.return_reason,'HOLD_REAR_UNKNOWN')
        self.p.reset()
        self.assertFalse(self.p.return_check(True,(-.45,0.)))
        self.assertEqual(self.p.return_reason,'HOLD_TRACK_LOST')


if __name__=='__main__':
    unittest.main()
