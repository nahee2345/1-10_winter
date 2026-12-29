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

    def drive(self,i,gap,ego=.8,near=(),**kw):
        stamp = self.frame(i,gap,ego,**kw)
        return self.t.update(1.2,0.,'TRACKING',stamp=stamp,wide=self.wide,
                             follow=self.a,yellow=self.yellow,guard=self.g,
                             age=.03,delta=.03,previous_speed=ego,near=near)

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
            v,w,state=self.drive(i,.53+.05*(i-4),ego=.3)
            self.t.confirm_command(True,v,state,.1,w)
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

    def propose(self,**kw):
        for i in range(4):
            out=self.drive(i,1.321+.064*(3-i),ego=1.2,**kw)
        return out

    def test_rejected_or_stopped_entry(self):
        for accepted,state in ((False,'COMMAND_REJECTED'),(True,'LIDAR_OBSTACLE_STOP'),
                               (True,'STALE_FRAME'),(True,'OVERTAKE_WAIT')):
            self.setUp()
            self.propose()
            self.assertIsNotNone(self.t.pending_entry)
            self.assertIsNone(self.p.origin)
            self.t.confirm_command(accepted,0.,state,.1,0.)
            self.assertEqual(self.t.phase,'FOLLOW')
            self.assertIsNone(self.t.path)
            self.assertIsNone(self.p.origin)
            self.assertEqual(self.p.counts['entries'],0)
            self.assertEqual(self.t.started,0)

    def test_guarded_entry_and_interruption(self):
        self.a=np.column_stack((np.linspace(.30,1.7114,40),np.zeros(40)))
        near=[dict(points_xy_m=p['points_xy_m'][:24]) for p in self.wide]
        self.wide=[dict(points_xy_m=p['points_xy_m'][:100]) for p in self.wide]
        v,w,state=self.propose(preview=1.7114,near=near)
        self.assertEqual(self.p.reason,'LOCAL_CONFIRMED_TARGET')
        self.assertAlmostEqual(self.p.closing,.64)
        self.assertAlmostEqual(self.p.lead,.56)
        v,w=self.p.limit(v,w)
        v,w,state=self.g.apply(v,w,state,.03,.03,self.t.path,1.2)
        self.t.confirm_command(True,v,state,.1,w)
        self.assertEqual(self.t.started,1)
        self.assertEqual(self.p.counts['entries'],1)
        origin=self.p.origin
        self.assertIsNotNone(origin)
        self.t.confirm_command(False,0.,'COMMAND_REJECTED',.1)
        self.assertEqual(self.t.phase,'MERGE_FOLLOW')
        self.assertIsNone(self.t.path)
        self.assertEqual(self.p.origin,origin)
        self.assertEqual(self.p.return_reason,'HOLD_TRACK_LOST')

    def test_short_preview_requires_matching_target(self):
        for kw in (dict(),dict(near=self.wide[:1]),dict(near=self.wide,merge=2.),
                   dict(near=self.wide,curve=1.9),dict(near=self.wide,extra=[(1.,.45)])):
            self.setUp()
            self.propose(preview=1.7114,**kw)
            self.assertIsNone(self.t.pending_entry)
        self.setUp()
        near=self.wide
        self.wide=[dict(points_xy_m=p['points_xy_m'][:52]) for p in near]
        self.propose(preview=1.7114,near=near)
        self.assertIsNone(self.t.pending_entry)

    def test_deadline_stays_with_track(self):
        for i in range(41):
            self.frame(i,1.)
        self.assertFalse(self.p.allowed)
        self.assertEqual(self.p.counts['deadline_follow'],1)
        old=self.p.lead_id
        for i in range(41,45):
            self.frame(i,2.5)
        self.assertNotEqual(self.p.lead_id,old)
        self.assertTrue(self.p.allowed)

    def test_new_conflict_during_change(self):
        v,w,state=self.propose()
        self.t.confirm_command(True,v,state,.1,w)
        self.drive(4,1.26,ego=1.2,extra=[(2.2,.45)])
        self.assertIsNone(self.t.path)
        self.assertNotEqual(self.t.reason,'TRIAL_CHANGING')

    def test_final_c1_stop(self):
        v,w,state=self.propose()
        self.g.points=np.array([[FRONT_EXTENT+.099,0.]])
        v,w,state=self.g.apply(v,w,state,.03,.03,self.t.path,1.2)
        self.assertEqual((v,w,state),(0.,0.,'LIDAR_OBSTACLE_STOP'))
        self.t.confirm_command(True,v,state,.1,w)
        self.assertIsNone(self.p.origin)
        self.assertEqual(self.t.started,0)

    def test_retry_same_moving_vehicle(self):
        for i in range(35):
            self.drive(i,1.,extra=[(1.,.45)])
            self.assertIsNone(self.t.pending_entry)
        old=self.p.lead_id
        for i in range(35,45):
            v,w,state=self.drive(i,1.)
            if self.t.pending_entry is not None:break
        self.assertEqual(self.p.lead_id,old)
        self.assertEqual(self.p.counts['retry_windows'],1)
        v,w,state=self.g.apply(v,w,state,.03,.03,self.t.path,.8)
        self.t.confirm_command(True,v,state,.1,w)
        self.assertEqual(self.t.started,1)

    def test_retries_respect_traffic_and_merges(self):
        for i in range(100):
            self.drive(i,1.,extra=[(1.,.45)] if i<50 else [],merge=None if i<50 else 1.)
            self.assertIsNone(self.t.pending_entry)
        self.assertGreaterEqual(self.p.counts['retry_windows'],2)

    def test_search_floor_uses_tracked_gap(self):
        for gap in (.099,.10,.101):
            self.setUp()
            self.t.shadow_prefix=True
            for i in range(4):v,w,state=self.drive(i,gap,ego=.6,preview=3.5)
            self.assertAlmostEqual(self.p.gap,gap)
            self.assertEqual(self.p.counts['paths_checked'],int(gap>=.10))
            if gap>=.10:
                self.assertLess(self.t.entry_front_gap,.10)
                self.assertIn('TRANSITION_OBSTACLE_CLEARANCE',self.t.entry_rejection_detail)
                self.assertNotEqual(self.t.entry_shadow_status,'FRONT_GAP_TOO_SHORT')
            self.assertEqual((v,w),(0.,0.))
            self.assertIsNone(self.t.pending_entry)
            self.assertEqual(self.t.started,0)

    def test_short_gap_entry_requires_final_guards(self):
        for gap in (.65,.75,.80):
            self.setUp()
            for i in range(4):v,w,state=self.drive(i,gap,ego=.6,preview=3.5)
            self.assertIsNotNone(self.t.pending_entry)
            self.assertGreaterEqual(self.t.candidate_obstacle_clearance,.13)
            self.assertGreaterEqual(self.t.command_arc_clearance,.13)
            v,w=self.p.limit(v,w)
            v,w,state=self.g.apply(v,w,state,.03,.03,self.t.path,.6)
            self.assertGreater(v,0.)
            self.t.confirm_command(True,v,state,.1,w)
            self.assertEqual(self.t.started,1)

    def test_speed_and_arc_can_veto_short_gap(self):
        for gap in (.75,.84):
            self.setUp()
            for i in range(4):v,w,state=self.drive(i,gap,ego=1.2,preview=3.5)
            self.assertGreater(self.p.counts['paths_checked'],0)
            if gap==.75:
                self.assertGreater(self.p.required,gap)
                self.assertEqual(self.t.entry_block_reason,'FRONT_GAP_TOO_SHORT')
            else:
                self.assertLess(self.t.command_arc_clearance,.13)
                self.assertEqual(self.t.reason,'COMMAND_ARC_OBSTACLE_CLEARANCE')
            v,w=self.p.limit(v,w)
            v,w,state=self.g.apply(v,w,state,.03,.03,self.t.path,1.2)
            self.t.confirm_command(True,v,state,.1,w)
            self.assertEqual(self.t.started,0)

    def test_short_gap_blocked_or_merge(self):
        for kw in (dict(extra=[(1.,.45)]),dict(merge=1.),dict(curve=1.)):
            self.setUp()
            for i in range(6):self.drive(i,.75,ego=.6,**kw)
            self.assertIsNone(self.t.pending_entry)
            self.assertEqual(self.t.started,0)

    def test_stopped_lead_restart_and_gap(self):
        for i in range(41):
            v,w,state=self.drive(i,.60,ego=0.)
        self.assertEqual((v,w,state),(0.,0.,'OVERTAKE_WAIT'))
        self.assertEqual(self.p.counts['retry_windows'],0)
        for i in range(41,45):
            v,w,state=self.drive(i,.60+.04*(i-40),ego=0.)
            if i<44:self.assertIsNone(self.t.pending_entry)
        self.assertGreater(v,0.)
        self.assertLess(v,.40)
        # Four moving scans, safe path at 76 cm. Still pending until accepted.
        self.assertIsNotNone(self.t.pending_entry)
        self.assertEqual(self.t.started,0)

    def test_moving_lead_preserves_nonzero_gap_speed(self):
        for i in range(5):
            self.frame(i,.65,ego=.6,merge=1.)
        v,w,state=self.t.follow_speed(.8,.08,'TRACKING',.6,.1)
        self.assertGreater(v,0.)
        self.assertLess(v,.6)
        self.assertAlmostEqual(w/v,.10)
        self.assertEqual(self.t.follow_speed(0.,0.,'TRACKING',.6,.1)[0],0.)
        self.g.points=np.array([[FRONT_EXTENT+.099,0.]])
        self.assertEqual(self.g.apply(v,w,state,.03,.03,self.a,.6)[0],0.)

    def test_recovery_ramp_straight_guarded(self):
        from stage71_camera_control import Stage71Controller
        from variable_branch_control import BranchControl
        def path(end):
            x=np.linspace(.29,end,120)
            return dict(points_xy_m=np.column_stack((x,np.zeros_like(x))).tolist(),length_m=end-.29)
        near,wide=path(.95),path(3.3)
        def simulate(mode):
            self.setUp()
            b=BranchControl(Stage71Controller(refine=12),enhanced=True,merge_priority=True)
            b.v=b.base.speed=.8
            if mode!='base':
                self.t.phase='CHANGING'
                self.t.last_stamp=1_000_000_000
                self.t.completion_pending=True
                for _ in range(4):self.t.confirm_command(True,.8,'TRACKING',.1,0.)
                self.assertEqual(self.t.phase,'PASSING')
                self.t.phase='FOLLOW'
            for i in range(1,101):
                stamp=1_000_000_000+i*20_000_000
                old=b.v
                v,w,state=b.update([near],MAX_V,[wide],stamp,boundary_visible=True)
                self.g.seq=i//5
                if mode=='merge':b.merge_distance=1.
                if mode=='traffic':self.g.points=np.array([[2.,.5]])
                if mode=='curve':b.base.curve_distance_m=1.
                v,w=self.p.recover_speed(v,w,state,stamp,self.g,.18 if mode=='stale' else .03,.03,self.t,b,old,.02)
                v,w,state=self.g.apply(v,w,state,.03,.03,b.base.follow_points,old)
                self.assertLessEqual(v,MAX_V)
                b.v=b.base.speed=v
                if v>=MAX_V-1e-6:return i
            self.fail('straight ramp did not reach speed cap')
        base=simulate('base')
        self.assertLess(simulate('clear'),base)
        for mode in ('merge','traffic','curve','stale'):
            self.assertEqual(simulate(mode),base)
            self.assertEqual(self.p.counts['recovery_ramp_proposals'],0)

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

    def test_multiple_targets_cannot_authorize_blind_return(self):
        self.p.lead_id=1
        self.p.begin((.225,.675),1)
        self.p.lead_id=2
        self.p.begin((.675,.225),1)
        self.assertEqual(self.p.origin,(.225,.675))
        self.p.objects=[(2,-1.,-.45,.8,0.,-1.4,True)]
        self.assertFalse(self.p.return_check(True,(-.45,0.)))
        self.assertEqual(self.p.return_reason,'HOLD_TRACK_LOST')
        self.p.objects.append((1,.1,-.45,.8,0.,-.3,True))
        self.assertFalse(self.p.return_check(True,(-.45,0.)))
        self.assertEqual(self.p.return_reason,'HOLD_PASS_UNCONFIRMED')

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
        self.assertEqual(self.p.return_reason,'HOLD_RETURN_TRAFFIC')
        self.p.objects=[(self.p.passed_id,-9.,-.45,0.,0.,-9.4,True)]
        self.assertFalse(self.p.return_check(True,(-.45,0.)))
        self.assertEqual(self.p.return_reason,'HOLD_REAR_UNKNOWN')
        self.p.reset()
        self.assertFalse(self.p.return_check(True,(-.45,0.)))
        self.assertEqual(self.p.return_reason,'HOLD_TRACK_LOST')


if __name__=='__main__':
    unittest.main()
