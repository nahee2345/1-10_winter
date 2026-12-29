import math,sys,unittest,os
from unittest.mock import patch
import xml.etree.ElementTree as E
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import numpy as np
from yellow_envelope_control import clearance,YellowGuard
from stage71_camera_control import straight_curvature,straight_error_cap,straight_predictive_cap,straight_r9_cap,straight_r10_accel,MAX_SPEED
from stage60_camera_control import MAX_K
from direct_receiver_fps import input_metrics
from merge_raw_recovery import trace_raw,raw_merge_candidate
from variable_branch_control import BranchControl,raster_corroborates,strong_branch_prefix,trace_near_prefix,unique_reseed,common_observed_prefix,reseed_with_common,near_only_reseed
from stage71_camera_control import Stage71Controller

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
    def test_brake_envelope_side_curve_trigger_only(self):
        from yellow_envelope_control import BrakeEnvelopeGuard,observed_brake_conflict
        for sign in (-1.,1.):
            k=sign*.25
            q=np.linspace(.20,1.65,200);t=k*q
            a=np.column_stack((np.sin(t)/k,(1-np.cos(t))/k))
            n=np.column_stack((-np.sin(t),np.cos(t)))
            p=np.vstack((a+.225*n,a-.225*n));p=p[(p[:,0]>=.25)&(p[:,0]<=1.55)]
            side=np.array([[.20,sign*.39]])
            g=BrakeEnvelopeGuard()
            # No added restriction in an ordinary bend without a close
            # observed side hazard; a stale scan cannot initiate the gate.
            self.assertEqual(g.apply(1.4,k*1.4,'TRACKING',p,1_000_000_000,0.,.02,
                                     lidar_points=side,lidar_valid=False),(1.4,k*1.4,'TRACKING'))
            v,w,state=g.apply(1.4,k*1.4,'TRACKING',p,1_017_000_000,0.,.02,
                              lidar_points=side,lidar_valid=True)
            self.assertEqual(state,'TRACKING');self.assertGreater(v,0.)
            self.assertLess(v,1.4);self.assertAlmostEqual(w/v,k)
            self.assertEqual(g.reason,'BRAKE_ENVELOPE_SPEED_CAP')
            self.assertEqual(g.path_kind,'STRAIGHTENED_STOP')
            # Accepted high-speed command cannot be erased by a later zero.
            g=BrakeEnvelopeGuard();g.confirm(1.4,k*1.4)
            out=g.apply(1.4,k*1.4,'TRACKING',p,2_000_000_000,1.4,.02,
                        lidar_points=side,lidar_valid=True)
            self.assertEqual(out,(0.,0.,'YELLOW_BRAKE_ENVELOPE_STOP'))
            self.assertEqual(g.reason,'BRAKE_ENVELOPE_OVERSPEED')
            g.confirm(0.,0.)
            g.apply(0.,0.,'LIDAR_OBSTACLE_STOP',p,2_017_000_000,0.,.02)
            self.assertGreater(g.speed_proxy,1.3)
            # Hold only briefly; fresh observed points on a plain straight
            # do not themselves impose a speed cap.
            h=BrakeEnvelopeGuard()
            self.assertEqual(h.apply(1.4,0.,'TRACKING',np.vstack((line(.225),line(-.225))),1_000_000_000,0.,.02,
                                     lidar_points=side,lidar_valid=True),(1.4,0.,'TRACKING'))
            self.assertEqual(observed_brake_conflict(np.empty((0,2)),k,0.,1.4,.25),(None,None))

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
    def test_r4_raster_current_support(self):
        res=.0025;h,w=400,640
        x=np.linspace(.29,1.2,60);a=np.column_stack((x,np.full_like(x,.02)))
        mask=np.zeros((h,w),np.uint8);valid=np.full_like(mask,255)
        col=round(w/2-.02/res-.5)
        mask[:,col-6:col+7]=255
        self.assertTrue(raster_corroborates(a,(mask,valid,res)))
        bad=mask.copy();bad[210:250]=0
        self.assertFalse(raster_corroborates(a,(bad,valid,res)))
        bad=valid.copy();bad[210:250]=0
        self.assertFalse(raster_corroborates(a,(mask,bad,res)))
        self.assertFalse(raster_corroborates(a,(np.roll(mask,25,axis=1),valid,res)))
        ambiguous=mask.copy();ambiguous[:,col+15:col+20]=255
        self.assertFalse(raster_corroborates(a,(ambiguous,valid,res)))
    def test_r4_recovery_requires_fresh_raster_and_unique_wide(self):
        res=.0025;h,w=400,640
        mask=np.zeros((h,w),np.uint8);valid=np.full_like(mask,255)
        mask[:,w//2-6:w//2+7]=255
        def p(length):
            x=np.linspace(.29,length,60)
            return dict(points_xy_m=np.column_stack((x,np.zeros_like(x))).tolist(),length_m=length-.29)
        near=p(.95);wide=p(2.)
        def run(obs,boundary=True,duplicate=False,stale=False):
            c=BranchControl(Stage71Controller(refine=4),enhanced=True,merge_fast=True)
            c.update([near],3.,[wide],30_000_000,boundary_visible=True)
            c.v=1.;c.base.speed=1.
            for i in range(1,5):
                stamp=30_000_000+i*16_000_000+(500_000_000 if stale else 0)
                v,w,state=c.update([],3.,[wide,wide] if duplicate else [wide],stamp,boundary_visible=boundary,near_observation=obs)
            return c,v,state
        c,v,state=run((mask,valid,res))
        self.assertGreater(c.raster_confirmed_frames,0)
        self.assertEqual(state,'RECOVERING_WIDE')
        self.assertLessEqual(v,1.10)
        for obs,boundary,duplicate,stale in ((None,True,False,False),((mask,valid,res),False,False,False),((mask,valid,res),True,True,False),((mask,valid,res),True,False,True)):
            c,v,state=run(obs,boundary,duplicate,stale)
            self.assertEqual(c.raster_confirmed_frames,0)
            self.assertLessEqual(v,.30)
    def test_r4_branch_prefix_requires_visibility_and_agreement(self):
        x=np.linspace(.29,1.2,50);a=np.column_stack((x,np.zeros_like(x)))
        self.assertTrue(strong_branch_prefix(a,a,0.,.2,1.5,True))
        self.assertFalse(strong_branch_prefix(a,a,0.,.2,1.5,False))
        self.assertFalse(strong_branch_prefix(a,a,0.,.6,1.5,True))
        self.assertFalse(strong_branch_prefix(a,a+[0.,.04],0.,.2,1.5,True))
        self.assertFalse(strong_branch_prefix(a,a,0.,.2,.8,True))
        self.assertEqual(straight_curvature(.03,.05,1.2,4),straight_curvature(.03,.05,1.2,3))
    def test_r5_reseed_current_pixels(self):
        res=.0025;h,w=400,640;mask=np.zeros((h,w),np.uint8);valid=np.full_like(mask,255)
        mask[:,w//2-6:w//2+7]=255
        obs=(mask,valid,res);x=np.linspace(.29,2.,80)
        q=dict(points_xy_m=np.column_stack((x,np.zeros_like(x))).tolist(),length_m=1.71)
        self.assertIsNotNone(trace_near_prefix(obs,0.))
        self.assertIsNotNone(unique_reseed(obs,0.,[q],0.)[0])
        self.assertIsNone(unique_reseed(obs,0.,[q,q],0.)[0])
        self.assertIsNone(unique_reseed(obs,0.,[q],1.5)[0])
        self.assertIsNone(trace_near_prefix((np.zeros_like(mask),valid,res),0.))
        self.assertIsNone(trace_near_prefix((mask,np.zeros_like(valid),res),0.))
        ambiguous=mask.copy();ambiguous[:,w//2+15:w//2+28]=255
        self.assertIsNone(trace_near_prefix((ambiguous,valid,res),0.))
        gap=mask.copy();gap[215:260]=0
        self.assertIsNone(trace_near_prefix((gap,valid,res),0.))
        c=BranchControl(Stage71Controller(refine=5),enhanced=True,merge_fast=True,reseed=True)
        n=trace_near_prefix(obs,0.)[0]
        c.update([n],3.,[q],30_000_000,boundary_visible=True)
        c.v=c.base.speed=1.1
        v,w,state=c.update([],3.,[q],46_000_000,boundary_visible=True,near_observation=obs)
        self.assertEqual(state,'TRACKING')
        self.assertEqual(c.reseed_frames,1)
        self.assertEqual(c.reason,'MERGE_RESEEDED')
        self.assertGreater(v,0.);self.assertLessEqual(v,1.10)
        c.update([],3.,[q],62_000_000,boundary_visible=False,near_observation=obs)
        self.assertEqual(c.reseed_frames,1)
        self.assertEqual(straight_curvature(.03,.05,1.2,5),straight_curvature(.03,.05,1.2,3))
    def test_r6_common_prefix_and_divergent_tail(self):
        x=np.linspace(.29,.92,64);a=np.column_stack((x,np.zeros_like(x)))
        t=np.linspace(.29,2.,172)
        def p(y):
            return dict(points_xy_m=np.column_stack((t,y)).tolist(),length_m=1.71)
        w1=p(np.zeros_like(t))
        w2=p(np.maximum(t-.77,0.)*.5)
        result,reason=common_observed_prefix(a,[w1,w2])
        self.assertEqual(reason,'COMMON_PREFIX')
        self.assertGreaterEqual(result[1][-1,0]-result[1][0,0],.30)
        self.assertLess(result[1][-1,0],.84)
        self.assertIsNone(common_observed_prefix(a,[])[0])
        self.assertIsNone(common_observed_prefix(a,[w1])[0])
        early=p(np.maximum(t-.48,0.)*1.0)
        self.assertIsNone(common_observed_prefix(a,[w1,early])[0])
        self.assertIsNone(common_observed_prefix(a,[w1,p(np.ones_like(t)*.20)])[0])
    def test_r6_common_recovery_requires_current_pixels_and_fresh_anchor(self):
        res=.0025;h,w=400,640;mask=np.zeros((h,w),np.uint8);valid=np.full_like(mask,255)
        mask[:,w//2-6:w//2+7]=255
        obs=(mask,valid,res);t=np.linspace(.29,2.,172)
        def p(y):
            return dict(points_xy_m=np.column_stack((t,y)).tolist(),length_m=1.71)
        q=p(np.zeros_like(t));q2=p(np.maximum(t-.77,0.)*.5)
        # Duplicate paths are ambiguous globally, yet identical over all
        # observed steering support. R5 rejects them, R6 truncates the tail.
        self.assertIsNone(unique_reseed(obs,0.,[q,q],0.)[0])
        result,reason=reseed_with_common(obs,0.,[q,q],0.)
        self.assertEqual(reason,'COMMON_PREFIX');self.assertIsNotNone(result)
        self.assertIsNone(reseed_with_common((np.zeros_like(mask),valid,res),0.,[q,q],0.)[0])
        self.assertIsNone(reseed_with_common(obs,0.,[q,q],1.5)[0])
        def run(boundary=True,stamp=46_000_000):
            c=BranchControl(Stage71Controller(refine=6),enhanced=True,merge_fast=True,reseed=True,common_prefix=True)
            n=trace_near_prefix(obs,0.)[0]
            c.update([n],3.,[q],30_000_000,boundary_visible=True)
            c.v=c.base.speed=1.
            v,w,state=c.update([],3.,[q,q],stamp,boundary_visible=boundary,near_observation=obs)
            return c,v,state
        c,v,state=run()
        self.assertEqual(state,'TRACKING');self.assertEqual(c.common_frames,1)
        self.assertGreater(v,.30);self.assertLessEqual(v,1.10)
        self.assertEqual(run(False)[0].common_frames,0)
        self.assertEqual(run(True,600_000_000)[0].common_frames,0)
        self.assertEqual(straight_curvature(.03,.05,1.2,6),straight_curvature(.03,.05,1.2,3))
    def test_r7_near_only_without_fabricated_wide(self):
        res=.0025;h,w=400,640;mask=np.zeros((h,w),np.uint8);valid=np.full_like(mask,255)
        mask[:,w//2-6:w//2+7]=255
        obs=(mask,valid,res)
        result,reason=near_only_reseed(obs,0.,[],[],0.)
        self.assertEqual(reason,'NEAR_ONLY')
        self.assertGreater(result[2],.30);self.assertLessEqual(result[2],1.10)
        x=np.linspace(.29,1.1,60)
        conflict=dict(points_xy_m=np.column_stack((x,.06+.2*(x-.29))).tolist(),length_m=.81)
        self.assertIsNone(near_only_reseed(obs,0.,[],[conflict],0.)[0])
        self.assertIsNone(near_only_reseed(obs,0.,[],[],1.)[0])
        self.assertIsNone(near_only_reseed((mask,np.zeros_like(valid),res),0.,[],[],0.)[0])
        short=mask.copy();short[:145]=0
        self.assertIsNone(near_only_reseed((short,valid,res),0.,[],[],0.)[0])
        def run(boundary=True,stamp=46_000_000):
            c=BranchControl(Stage71Controller(refine=7),enhanced=True,merge_fast=True,reseed=True,common_prefix=True,near_only=True)
            n=trace_near_prefix(obs,0.)[0]
            c.update([n],3.,[n],30_000_000,boundary_visible=True)
            c.v=c.base.speed=1.
            v,w,state=c.update([],3.,[],stamp,boundary_visible=boundary,near_observation=obs)
            return c,v,state
        c,v,state=run()
        self.assertEqual(state,'TRACKING');self.assertEqual(c.reason,'MERGE_NEAR_ONLY')
        self.assertEqual(c.near_only_frames,1)
        self.assertEqual(c.base.preview_m,0.)
        self.assertGreater(v,.30);self.assertLessEqual(v,1.10)
        self.assertEqual(run(False)[0].near_only_frames,0)
        self.assertEqual(run(True,600_000_000)[0].near_only_frames,0)
        self.assertEqual(straight_curvature(.03,.05,1.2,7),straight_curvature(.03,.05,1.2,3))
    def test_merge_priority_requires_observed_merge_and_safe_first_window(self):
        from variable_branch_control import observed_merge_distance
        from merge_priority import MergePriority,choose_priority
        from c1_tracking import Track,DEFAULT_MASK,blocked
        from c1_follow_guard import C1FollowGuard
        x=np.linspace(.29,2.,120);selected=np.column_stack((x,np.zeros_like(x)))
        def guide(y):return dict(points_xy_m=np.column_stack((x,y)).tolist(),length_m=1.71)
        converging=guide(np.maximum(0.,.40*(1.55-x)))
        diverging=guide(.20+.15*(x-.29))
        parallel=guide(np.full_like(x,.45))
        merge=observed_merge_distance(selected,[converging])
        self.assertIsNotNone(merge)
        self.assertIsNone(observed_merge_distance(selected,[diverging,parallel]))
        def track(px=-.60,py=.50,vx=-.50,vy=-.07,stamp=1.):
            return Track(1,((px-.02,py),(px+.02,py)),(px,py),stamp,(vx,vy),5)
        t=track()
        self.assertFalse(any(blocked(math.atan2(y,z-.225),DEFAULT_MASK) for z,y in t.points))
        def decide(t,stable={1},support=2.3):
            return choose_priority([t],stable,1.,1.50,support,1.50,1.95)
        self.assertEqual(decide(t),'MERGE_ADVANCE_FIRST')
        self.assertEqual(decide(track(px=-.30)),'MERGE_YIELD_CONFLICT')
        self.assertEqual(decide(t,set()),'MERGE_TRACK_UNCERTAIN')
        self.assertEqual(decide(t,support=1.5),'MERGE_GEOMETRY_OR_HEADROOM')
        self.assertEqual(decide(track(vy=.10)),'MERGE_NO_TRACKED_CONFLICT')
        self.assertEqual(decide(track(stamp=.90)),'MERGE_TRACK_UNCERTAIN')
        self.assertEqual(choose_priority([],set(),1.,1.5,2.3,1.5,1.95),'MERGE_NO_TRACKED_CONFLICT')
        guard=C1FollowGuard();guard.valid=True;guard.points=np.array(t.points)
        c=MergePriority();c.tracks=(t,);c.stable={1};c.last_scan=1.
        path=np.column_stack((np.linspace(.30,2.3,100),np.zeros(100)))
        def apply(age=.05):
            return c.apply(1.50,0.,'TRACKING',guard,age,.05,path,1.50,.02,1.50,2.30,1.53,1.95,0.)
        v,w,_=apply();self.assertAlmostEqual(v,1.53);self.assertEqual(w,0.)
        c.confirm(True,v);self.assertEqual(c.confirmed_frames,1)
        guard.points=np.vstack((guard.points,[[.70,0.]]))
        self.assertEqual(apply()[0],1.50);self.assertEqual(c.reason,'MERGE_ADVANCE_STATIC_VETO')
        self.assertEqual(apply(.30)[0],1.50)
        c.tracks=(track(px=-.30),);guard.points=np.array(c.tracks[0].points)
        self.assertLess(apply()[0],1.50);self.assertEqual(c.reason,'MERGE_YIELD_CONFLICT')
        # The relative tracker requires distinct fresh scan frames and
        # discards its velocity proxy if the commanded yaw is excessive.
        from c1_tracking import Cluster,ScanFrame
        tracker=MergePriority()
        for i in range(4):
            ts=2.+i*.10;x0=-.40-i*.05;y0=.55-i*.007
            guard.scan_frame=ScanFrame(ts,(Cluster(((x0-.02,y0),(x0+.02,y0))),),.8,.2)
            tracker.observe(guard,.05,.05,1.50,0.)
        self.assertTrue(tracker.stable)
        tracker.observe(guard,.05,.05,1.50,.35)
        self.assertFalse(tracker.stable);self.assertIsNone(tracker.last_scan)
        # No implicit promotion without a currently observed merge.
        self.assertEqual(c.apply(1.5,0.,'TRACKING',guard,.05,.05,path,1.5,.02,None,2.3,1.53,1.95,0.)[0],1.5)
    def test_r12_merge_priority_nominal_recovery_is_capped(self):
        res=.0025;h,w=400,640;mask=np.zeros((h,w),np.uint8);valid=np.full_like(mask,255)
        mask[:,w//2-6:w//2+7]=255;obs=(mask,valid,res)
        x=np.linspace(.29,2.,100);p=dict(points_xy_m=np.column_stack((x,np.zeros_like(x))).tolist(),length_m=1.71)
        n=trace_near_prefix(obs,0.)[0]
        c=BranchControl(Stage71Controller(refine=12),enhanced=True,merge_fast=True,reseed=True,common_prefix=True,
            near_only=True,raw_merge=True,merge_preview=True,merge_priority=True)
        c.update([n],3.,[p],30_000_000,boundary_visible=True)
        c.v=c.base.speed=1.10
        for i in range(1,60):v,w,state=c.update([],3.,[p],30_000_000+i*17_000_000,boundary_visible=True,near_observation=obs)
        self.assertEqual(c.reason,'MERGE_PREVIEW_CONFIRMED')
        self.assertAlmostEqual(v,1.50);self.assertIsNone(c.merge_distance);self.assertIsNone(c.priority_v)
    def test_r12_merge_preview_promotes_only_current_long_unique_guide(self):
        from variable_branch_control import confirmed_merge_preview
        from merge_raw_recovery import raw_merge_preview
        def obs(res,forward,lateral,kind='joined'):
            h=round(forward/res);w=round(2*lateral/res)
            x=(h-np.arange(h)-.5)*res;y=(w/2-np.arange(w)-.5)*res
            if kind=='joined':
                m=np.broadcast_to(np.abs(y[None,:])<=.015,(h,w))
            elif kind=='y':
                sep=np.maximum(0.,.05-.20*(x-.285))
                m=(np.abs(y[None,:]-sep[:,None]/2)<=.015)|(np.abs(y[None,:]+sep[:,None]/2)<=.015)
            elif kind=='short':
                m=np.broadcast_to(np.abs(y[None,:])<=.015,(h,w)).copy();m[x>.99]=False
            elif kind=='split':
                sep=np.maximum(0.,.35*(x-1.00))
                m=(np.abs(y[None,:]-sep[:,None]/2)<=.015)|(np.abs(y[None,:]+sep[:,None]/2)<=.015)
            else:raise ValueError(kind)
            mask=m.astype(np.uint8)*255
            return mask,np.full_like(mask,255),res
        def guide(length,diverge=False):
            x=np.linspace(.29,length,80);y=np.maximum(x-1.05,0.)*.35 if diverge else np.zeros_like(x)
            return dict(points_xy_m=np.column_stack((x,y)).tolist(),length_m=length-.29)
        def controller():
            return BranchControl(Stage71Controller(refine=12),enhanced=True,merge_fast=True,reseed=True,
                common_prefix=True,near_only=True,raw_merge=True,merge_preview=True)
        n=obs(.0025,1.,.8)
        wide=guide(2.)
        near_seed=np.asarray(guide(.95)['points_xy_m'])
        self.assertIsNotNone(confirmed_merge_preview(near_seed,wide,[wide],0.,0.))
        self.assertIsNone(confirmed_merge_preview(near_seed,wide,[wide,guide(2.,True)],0.,0.))
        self.assertIsNone(confirmed_merge_preview(near_seed,guide(.95),[],0.,0.))
        # A unique, fresh wide preview can lift a fixed 1.10 m/s recovery
        # ceiling only from the third consistent frame onward. Normal ramp wins.
        c=controller();c.update([guide(.95)],3.,[wide],30_000_000,boundary_visible=True)
        c.v=c.base.speed=1.10
        for i in range(1,40):
            prev=c.v
            v,w,state=c.update([],3.,[wide],30_000_000+i*17_000_000,boundary_visible=True,near_observation=n)
            self.assertLessEqual(v,prev+1.5*.017+1e-8)
            if i<3:self.assertLessEqual(v,1.10)
        self.assertEqual(c.reason,'MERGE_PREVIEW_CONFIRMED')
        self.assertGreater(v,1.67);self.assertLessEqual(v,1.95)
        self.assertGreater(c.preview_frames,0)
        # Raw Y and already-joined restarts must both sustain fresh dual-scale
        # observations; short and diverging tails keep their original caps.
        for kind in ('joined','y','short','split'):
            c=controller();near=obs(.0025,1.,.8,'y' if kind=='y' else 'joined')
            raw_wide=obs(.005,3.5,1.5,kind)
            c.update([guide(.95)],3.,[guide(.95)],30_000_000,boundary_visible=True)
            c.v=c.base.speed=0.;c.stamp=1_000_000_000
            for i in range(1,100):
                prev=c.v
                v,w,state=c.update([],3.,[],1_000_000_000+i*17_000_000,boundary_visible=True,raw_observations=(near,raw_wide))
                self.assertLessEqual(v,prev+1.5*.017+1e-8)
                if i<=4:self.assertEqual(c.preview_frames,0)
            if kind in ('joined','y'):
                self.assertGreater(v,1.67);self.assertLessEqual(v,1.95)
                self.assertGreater(c.preview_raw_frames,0)
                self.assertEqual(c.reason,'MERGE_RAW_PREVIEW')
                stamp=1_000_000_000+100*17_000_000
                v,w,state=c.update([],3.,[],stamp,boundary_visible=False,raw_observations=(near,raw_wide))
                self.assertEqual(v,0.);self.assertIsNone(c.preview_cap);self.assertEqual(c.preview_streak,0)
            else:
                self.assertLessEqual(v,.45);self.assertEqual(c.preview_frames,0)
        # Validity loss and contradicted current geometry cannot be reused.
        bad=obs(.005,3.5,1.5)
        mask=bad[0].copy();x=(mask.shape[0]-np.arange(mask.shape[0])-.5)*bad[2];mask[(x>.99)&(x<1.30)]=0
        self.assertIsNone(raw_merge_preview(near_seed,(mask,bad[1],bad[2]),0.))
    def test_r8_raw_y_and_restart(self):
        def obs(res,forward,lateral,merge=True):
            h=round(forward/res);w=round(2*lateral/res)
            x=(h-np.arange(h)-.5)*res
            y=(w/2-np.arange(w)-.5)*res
            # Synthetic measured-scale Y: 30mm stripes, 50mm initial
            # separation, merging to a single stripe near x=.50m.
            sep=np.maximum(.0,.05-.20*(x-.285)) if merge else np.full_like(x,.05)
            m=(np.abs(y[None,:]-sep[:,None]/2)<=.015)|(np.abs(y[None,:]+sep[:,None]/2)<=.015)
            mask=m.astype(np.uint8)*255
            return mask,np.full_like(mask,255),res
        n=obs(.0025,1.,.8);wide=obs(.005,3.5,1.5)
        result,reason=raw_merge_candidate(n,wide,0.,0.)
        self.assertEqual(reason,'RAW_Y_CONFIRMED');self.assertIsNotNone(result)
        self.assertIsNone(raw_merge_candidate(obs(.0025,1.,.8,False),wide,0.,0.)[0])
        self.assertIsNone(raw_merge_candidate(n,(wide[0],np.zeros_like(wide[1]),wide[2]),0.,0.)[0])
        self.assertIsNone(raw_merge_candidate(n,wide,0.,1.5)[0])
        c=BranchControl(Stage71Controller(refine=8),enhanced=True,merge_fast=True,reseed=True,common_prefix=True,near_only=True,raw_merge=True)
        x=np.linspace(.29,.95,40);p=dict(points_xy_m=np.column_stack((x,np.zeros_like(x))).tolist(),length_m=.66)
        c.update([p],3.,[p],30_000_000,boundary_visible=True)
        c.v=c.base.speed=0.;c.stamp=1_000_000_000
        for i in range(1,4):
            v,w,state=c.update([],3.,[],1_000_000_000+i*17_000_000,boundary_visible=True,raw_observations=(n,wide))
            if i<3:self.assertEqual(v,0.)
        self.assertEqual(c.reason,'MERGE_RAW_Y');self.assertEqual(c.raw_frames,1)
        self.assertGreater(v,0.);self.assertLessEqual(v,.85)
        v,w,state=c.update([],3.,[],1_068_000_000,boundary_visible=False,raw_observations=(n,wide))
        self.assertEqual(v,0.);self.assertEqual(c.raw_streak,0)
        self.assertEqual(straight_curvature(.03,.05,1.2,8),straight_curvature(.03,.05,1.2,7))
    def test_raw_already_joined_restart_requires_both_current_narrow_stripes(self):
        def obs(res,forward,lateral,kind='joined'):
            h=round(forward/res);w=round(2*lateral/res)
            x=(h-np.arange(h)-.5)*res
            y=(w/2-np.arange(w)-.5)*res
            if kind=='joined':
                m=np.broadcast_to(np.abs(y[None,:])<=.015,(h,w))
            elif kind=='short_y':
                # Pair visible for only two near samples before joining.
                sep=np.maximum(0.,.046-.95*(x-.285))
                m=(np.abs(y[None,:]-sep[:,None]/2)<=.015)|(np.abs(y[None,:]+sep[:,None]/2)<=.015)
            elif kind=='parallel':
                m=np.broadcast_to((np.abs(y[None,:]-.035)<=.015)|(np.abs(y[None,:]+.035)<=.015),(h,w))
            elif kind=='broad':
                m=np.broadcast_to(np.abs(y[None,:])<=.045,(h,w))
            elif kind=='offset':
                m=np.broadcast_to(np.abs(y[None,:]-.060)<=.015,(h,w))
            else:raise ValueError(kind)
            mask=m.astype(np.uint8)*255
            return mask,np.full_like(mask,255),res
        near=obs(.0025,1.,.8);wide=obs(.005,3.5,1.5)
        self.assertIsNone(raw_merge_candidate(near,wide,0.,0.)[0])
        for n in (near,obs(.0025,1.,.8,'short_y')):
            result,reason=raw_merge_candidate(n,wide,0.,0.,allow_joined=True)
            self.assertEqual(reason,'RAW_JOINED_PREFIX_CONFIRMED')
            self.assertIsNotNone(result);self.assertLessEqual(result[2],.45)
        for kind in ('parallel','broad','offset'):
            self.assertIsNone(raw_merge_candidate(obs(.0025,1.,.8,kind),wide,0.,0.,allow_joined=True)[0])
            self.assertIsNone(raw_merge_candidate(near,obs(.005,3.5,1.5,kind),0.,0.,allow_joined=True)[0])
        self.assertIsNone(raw_merge_candidate(near,(wide[0],np.zeros_like(wide[1]),wide[2]),0.,0.,allow_joined=True)[0])
        gap=near[0].copy();gap[190:220]=0
        self.assertIsNone(raw_merge_candidate((gap,near[1],near[2]),wide,0.,0.,allow_joined=True)[0])
        self.assertIsNone(raw_merge_candidate(near,wide,0.,1.0,allow_joined=True)[0])
        c=BranchControl(Stage71Controller(refine=12),enhanced=True,merge_fast=True,reseed=True,common_prefix=True,near_only=True,raw_merge=True)
        x=np.linspace(.29,.95,40);p=dict(points_xy_m=np.column_stack((x,np.zeros_like(x))).tolist(),length_m=.66)
        c.update([p],3.,[p],30_000_000,boundary_visible=True)
        c.v=c.base.speed=0.;c.stamp=1_000_000_000
        for i in range(1,4):
            v,w,state=c.update([],3.,[],1_000_000_000+i*17_000_000,boundary_visible=True,raw_observations=(near,wide))
            if i<3:self.assertEqual(v,0.)
        self.assertEqual(c.reason,'MERGE_RAW_JOINED');self.assertEqual(c.raw_joined_frames,1)
        self.assertGreater(v,0.);self.assertLessEqual(v,.45)
        # Continue past the initial .30m/s gate only with freshly verified
        # evidence on every frame; do not create a stop/restart oscillator.
        for i in range(4,30):
            v,w,state=c.update([],3.,[],1_000_000_000+i*17_000_000,boundary_visible=True,raw_observations=(near,wide))
            self.assertGreater(v,0.);self.assertLessEqual(v,.45)
        self.assertGreater(v,.30)
        v,w,state=c.update([],3.,[],1_510_000_000,boundary_visible=False,raw_observations=(near,wide))
        self.assertEqual(v,0.);self.assertEqual(c.raw_streak,0)

    def test_r9_small_error_and_restoring_gain(self):
        for off in (-.018,-.005,0.,.005,.018):
            for h in (-.05,0.,.05):
                self.assertEqual(straight_curvature(off,h,1.2,9),straight_curvature(off,h,1.2,8))
        for sign in (-1,1):
            self.assertGreater(abs(straight_curvature(sign*.04,0.,1.2,9)),abs(straight_curvature(sign*.04,0.,1.2,8)))
            self.assertGreater(abs(straight_curvature(sign*.04,sign*.05,1.2,9)),abs(straight_curvature(sign*.04,sign*.05,1.2,8)))
        self.assertAlmostEqual(straight_curvature(-.04,-.05,1.2,9),-straight_curvature(.04,.05,1.2,9))
        self.assertLessEqual(abs(straight_curvature(.2,.8,.1,9)),MAX_K)
    def test_r9_predictive_cap(self):
        self.assertEqual(straight_r9_cap(.005,.005,MAX_SPEED)[0],MAX_SPEED)
        for off in (-.08,-.03,-.02,0.,.02,.03,.08):
            for h in (-.15,0.,.15):
                for v in (0.,1.,MAX_SPEED):
                    c,p=straight_r9_cap(off,h,v)
                    old,oldp=straight_predictive_cap(off,h,v)
                    self.assertLessEqual(c,old)
                    self.assertGreaterEqual(c,6.5/3.6-1e-12)
                    self.assertGreaterEqual(p,oldp)
                    self.assertEqual(straight_r9_cap(-off,-h,v),(c,p))
        # Compare in the unsaturated region, and independently require the
        # shared floor in the original saturated regression case.
        for sign in (-1,1):
            off,h=sign*.025,sign*.015
            c,_=straight_r9_cap(off,h,MAX_SPEED)
            old,_=straight_predictive_cap(off,h,MAX_SPEED)
            self.assertGreater(c,6.5/3.6)
            self.assertLess(c,old)
            self.assertLess(old,MAX_SPEED)
            self.assertAlmostEqual(straight_r9_cap(sign*.025,sign*.04,MAX_SPEED)[0],6.5/3.6)
            self.assertAlmostEqual(straight_predictive_cap(sign*.025,sign*.04,MAX_SPEED)[0],6.5/3.6)
    def test_r10_accel_gates_and_symmetry(self):
        self.assertAlmostEqual(straight_r10_accel(.005,.005,.05,2.5,True,True),2.2)
        for args in ((.02,0.,0.,2.5,True,True),(0.,math.radians(2.5),0.,2.5,True,True),
                     (0.,0.,.2,2.5,True,True),(0.,0.,0.,1.79,True,True),
                     (0.,0.,0.,2.5,False,True),(0.,0.,0.,2.5,True,False)):
            self.assertAlmostEqual(straight_r10_accel(*args),1.5)
        for off in (0.,.01,.015,.02,.04):
            for h in (0.,.02,.05):
                a=straight_r10_accel(off,h,.05,2.5,True,True)
                self.assertGreaterEqual(a,1.5);self.assertLessEqual(a,2.2)
                self.assertEqual(a,straight_r10_accel(-off,-h,-.05,2.5,True,True))
                self.assertEqual(straight_curvature(off,h,1.2,10),straight_curvature(off,h,1.2,9))
    def test_r10_integrated_straight_ramp_and_stop(self):
        def p(end):
            x=np.linspace(.29,end,120)
            return dict(points_xy_m=np.column_stack((x,np.zeros_like(x))).tolist(),length_m=end-.29)
        near=p(.95);wide=p(3.3)
        c=BranchControl(Stage71Controller(refine=10),enhanced=True,merge_fast=True,reseed=True,common_prefix=True,near_only=True,raw_merge=True)
        for i in range(1,45):
            old=c.base.speed
            v,w,state=c.update([near],MAX_SPEED,[wide],i*17_000_000,boundary_visible=True)
            self.assertLessEqual(v,c.base.speed_limit_mps+1e-9)
            self.assertLessEqual(v,old+2.2*.017+(.03*2.2 if i==1 else 0)+1e-9)
        self.assertGreater(c.base.straight_boost_planned_frames,0)
        old=c.base.speed
        v,w,state=c.update([near],MAX_SPEED,[wide],45*17_000_000,boundary_visible=False)
        self.assertLessEqual(v,old+1.5*.017+1e-9)
        self.assertEqual(c.base.accel_limit_mps2,1.5)
        v,w,state=c.update([],MAX_SPEED,[],46*17_000_000,boundary_visible=False)
        self.assertEqual(v,0.);self.assertEqual(w,0.)
    def test_c1_profile_retains_mount_and_scan(self):
        from moving_hardware_profile import configure_ranging,hardware_sha,C1_SHA
        xml="""<model><link name="base_link"><inertial><mass>3</mass></inertial>
        <visual name="c1_base_visual"/><visual name="proxy_jetson_visual"/>
        <collision name="c1_plate_collision"/>
        <sensor name="rplidar_c1" type="gpu_lidar"><pose>0.225 0 0.0713 0 0 0</pose>
        <topic>/lidar/c1/scan</topic><update_rate>10</update_rate>
        <lidar><scan><horizontal><samples>500</samples></horizontal></scan><range><min>0.05</min><max>12</max></range></lidar></sensor>
        </link></model>"""
        with patch.dict(os.environ,{'TT02_VEHICLE_PROFILE':'c1'}):
            m=E.fromstring(xml);meta=configure_ranging(m)
            self.assertEqual(hardware_sha(),C1_SHA)
            self.assertTrue(meta['lidar_enabled']);self.assertFalse(meta['lidar_control_enabled'])
            self.assertIsNotNone(m.find('.//sensor'))
            for invalid in (xml.replace('500','720'),xml.replace('0.0713','0.060'),xml.replace('>3<','>3.2<')):
                with self.assertRaises(ValueError):configure_ranging(E.fromstring(invalid))
        with patch.dict(os.environ,{'TT02_VEHICLE_PROFILE':'legacy'}):
            m=E.fromstring(xml);meta=configure_ranging(m)
            self.assertFalse(meta['lidar_enabled']);self.assertIsNone(m.find('.//sensor'))
    def test_r11_straight_damping_and_lidar_guard(self):
        from c1_follow_guard import C1FollowGuard,swept_gap
        self.assertEqual(straight_curvature(.04,.04,1.2,11),straight_curvature(.04,.04,1.2,10))
        self.assertGreater(straight_curvature(0.,.03,1.2,11),straight_curvature(0.,.03,1.2,10))
        self.assertAlmostEqual(straight_curvature(0.,-.03,1.2,11),-straight_curvature(0.,.03,1.2,11))
        self.assertIsNone(swept_gap(np.array([[1.,.45]]),0.,3.))
        self.assertLess(swept_gap(np.array([[1.,0.]]),0.,3.),.65)
        self.assertIsNotNone(swept_gap(np.array([[.85,.55]]),1.,2.))
        g=C1FollowGuard();angles=(-math.pi,2*math.pi/500)
        rays=np.full(500,np.inf);rays[250]=1.
        g.ingest(1,1000000000,angles,rays)
        v,w,state=g.apply(3.,0.,'TRACKING',.05,.05)
        self.assertGreater(v,0.);self.assertLess(v,3.);self.assertEqual(w,0.)
        rays[250]=.18;g.ingest(2,1100000000,angles,rays)
        self.assertEqual(g.apply(2.,0.,'TRACKING',.05,.05),(0.,0.,'LIDAR_OBSTACLE_STOP'))
        rays[:]=np.inf;g.ingest(3,1200000000,angles,rays)
        self.assertEqual(g.apply(2.,.2,'TRACKING',.05,.05),(2.,.2,'TRACKING'))
        self.assertEqual(g.reason,'NO_OBSERVED_CONFLICT_UNKNOWN')
        self.assertEqual(g.apply(2.,.2,'TRACKING',.21,.05),(0.,0.,'LIDAR_UNAVAILABLE'))
        self.assertEqual(g.apply(0.,0.,'CENTRAL_PATH_UNCERTAIN',.05,.05),(0.,0.,'CENTRAL_PATH_UNCERTAIN'))
        rays[:]=np.nan;g.ingest(4,1300000000,angles,rays)
        self.assertEqual(g.apply(2.,0.,'TRACKING',.05,.05),(0.,0.,'LIDAR_UNAVAILABLE'))
    def test_brake_uses_previous_speed_and_minimum_clearance(self):
        from c1_follow_guard import C1FollowGuard
        g=C1FollowGuard();g.valid=True;g.points=np.array([[1.2,0.]])
        self.assertEqual(g.apply(.8,0.,'TRACKING',.05,.05,previous_speed=1.5),
                         (0.,0.,'LIDAR_OBSTACLE_STOP'))
        g.points=np.array([[.48,0.]])
        self.assertEqual(g.apply(.3,0.,'TRACKING',.05,.05),
                         (0.,0.,'LIDAR_OBSTACLE_STOP'))
        g.points=np.array([[1.2,.45]])
        self.assertEqual(g.apply(.8,0.,'TRACKING',.05,.05,previous_speed=1.5),
                         (.8,0.,'TRACKING'))
    def test_early_gap_requires_new_scans_and_rechecks_before_steering(self):
        from single_target_overtake_trial import SingleTargetOvertakeTrial
        from c1_follow_guard import C1FollowGuard
        x=np.linspace(.30,2.4,100)
        def guide(y):return dict(points_xy_m=np.column_stack((x-.1285,np.full_like(x,y))).tolist())
        yellow=np.vstack((line(-.225,.20,1.55),line(.675,.20,1.55)))
        g=C1FollowGuard();g.valid=True
        def step(t,i,px=.90,blocked=False,age=.05,freeze=False):
            g.seq=1 if freeze else i+1
            g.points=np.column_stack((np.full(9,px),np.linspace(-.125,.125,9)))
            if blocked:g.points=np.vstack((g.points,[[1.2,.45]]))
            return t.update(1.2,0.,'TRACKING',stamp=1_000_000_000+i*100_000_000,
                            wide=[guide(0.),guide(.45)],follow=np.column_stack((x,np.zeros_like(x))),
                            yellow=yellow,guard=g,age=age,delta=.05,previous_speed=.45)
        for enabled,wait in ((False,50),(True,10)):
            t=SingleTargetOvertakeTrial(10,early_pass=enabled)
            for i in range(wait):self.assertEqual(step(t,i),(1.2,0.,'TRACKING'))
            v,w,_=step(t,wait)
            self.assertAlmostEqual(v,.37);self.assertEqual(w,0.)
            self.assertEqual(t.early_gap_attempts,int(enabled))
            self.assertIsNone(t.path)
            self.assertGreater(step(t,wait+1,px=1.40)[1],0.)
            self.assertEqual(t.phase,'CHANGING')
            self.assertGreaterEqual(t.command_arc_clearance,.13)
        for mode in ('stale','blocked','repeat','rejected','opening'):
            t=SingleTargetOvertakeTrial(10,early_pass=True)
            for i in range(12):
                step(t,i,px=1.10 if mode=='opening' and i>=6 else .90,
                     age=.30 if mode=='stale' and i==6 else .05,
                     blocked=mode=='blocked' and i==6,freeze=mode=='repeat')
                if i==6 and mode=='rejected':t.confirm_command(False,0.,'COMMAND_REJECTED',.10)
            self.assertEqual(t.gap_open_attempts,0,mode)
            self.assertEqual(t.started,0,mode)
        t=SingleTargetOvertakeTrial(10,early_pass=True)
        for i in range(11):step(t,i)
        self.assertEqual(step(t,11,px=1.40,blocked=True)[1],0.)
        self.assertIsNone(t.path)
        with self.assertRaises(ValueError):SingleTargetOvertakeTrial(1,early_pass=True)

    def test_early_pass_uses_only_visible_outer_yellow_edges(self):
        from yellow_envelope_control import observed_points
        from single_target_overtake_trial import SingleTargetOvertakeTrial
        from c1_follow_guard import C1FollowGuard
        near=np.zeros((400,640),np.uint8);wide=np.zeros((700,600),np.uint8)
        near[:,410:412]=255
        wide[455:520,74:76]=255
        scales=[dict(result=dict(yellow=a)) for a in (near,wide)]
        x=np.linspace(.30,2.4,100)
        def guide(y):return dict(points_xy_m=np.column_stack((x-.1285,np.full_like(x,y))).tolist())
        def run(enabled,blocked=False):
            p=observed_points(scales,.0025,.005,wide_edges=enabled)
            g=C1FollowGuard();g.valid=True
            g.points=np.column_stack((np.full(9,1.70),np.linspace(-.125,.125,9)))
            if blocked:g.points=np.vstack((g.points,[[1.2,.45]]))
            t=SingleTargetOvertakeTrial(10,early_pass=enabled)
            cmd=t.update(1.2,0.,'TRACKING',stamp=1_000_000_000,wide=[guide(0.),guide(.45)],
                         follow=np.column_stack((x,np.zeros_like(x))),yellow=p,guard=g,
                         age=.05,delta=.05,previous_speed=1.2)
            return t,cmd
        self.assertEqual(run(False)[0].phase,'FOLLOW')
        t,cmd=run(True)
        self.assertEqual(t.phase,'CHANGING');self.assertGreater(cmd[1],0.)
        self.assertGreaterEqual(t.command_arc_clearance,.13)
        self.assertEqual(run(True,True)[0].phase,'FOLLOW')
        wide.fill(0)
        self.assertEqual(run(True)[0].phase,'FOLLOW')

    def test_fleet_gap_open_and_recheck_swept_path(self):
        from c1_follow_guard import C1FollowGuard
        from single_target_overtake_trial import SingleTargetOvertakeTrial
        x=np.linspace(.30,2.4,100);follow=np.column_stack((x,np.zeros_like(x)))
        def guide(y):return dict(points_xy_m=np.column_stack((x-.1285,np.full_like(x,y))).tolist())
        yellow=np.vstack((line(-.225,.20,1.55),line(.675,.20,1.55)))
        g=C1FollowGuard();g.valid=True
        def call(t,px,stamp=1_000_000_000,previous=.45,extra=(),age=.05,short=False):
            g.points=np.vstack((np.column_stack((np.full(9,px),np.linspace(-.125,.125,9))),
                               np.asarray(extra,float).reshape(-1,2)))
            return t.update(1.2,0.,'TRACKING',stamp=stamp,wide=[guide(0.),guide(.45)],
                follow=follow[follow[:,0]<=1.25] if short else follow,yellow=yellow,
                guard=g,age=age,delta=.05,previous_speed=previous)
        t=SingleTargetOvertakeTrial(10)
        for i in range(50):
            self.assertEqual(call(t,.90,1_000_000_000+i*100_000_000),(1.2,0.,'TRACKING'))
        self.assertEqual(t.gap_open_attempts,0)
        self.assertEqual(t.reason,'FOLLOW_WAIT_CLEARANCE_5S')
        v,w,state=call(t,.90,6_000_000_000)
        self.assertEqual(t.reason,'GAP_OPEN_FOR_OVERTAKE');self.assertAlmostEqual(v,.37)
        self.assertIsNone(t.path);self.assertEqual(t.started,0)
        v,w,state=call(t,1.40,6_100_000_000,previous=.10)
        self.assertEqual(t.phase,'CHANGING');self.assertGreater(v,0.);self.assertGreater(w,0.)
        self.assertEqual(t.gap_open_to_change,1)
        self.assertGreaterEqual(t.candidate_obstacle_clearance,.13)
        t=SingleTargetOvertakeTrial(10)
        for i in range(51):
            self.assertEqual(call(t,.90,1_000_000_000+i*100_000_000,extra=((1.2,.45),)),(1.2,0.,'TRACKING'))
        self.assertEqual(t.gap_open_attempts,0)
        t=SingleTargetOvertakeTrial(10)
        for i in range(80):
            result=call(t,.90,1_000_000_000+i*100_000_000,previous=.10)
        self.assertEqual(t.reason,'GAP_OPEN_FOR_OVERTAKE')
        self.assertEqual(t.gap_open_since,6_000_000_000)
        result=call(t,.90,9_000_000_000,previous=.10)
        self.assertEqual(t.reason,'GAP_OPEN_TIMEOUT_FOLLOW');self.assertEqual(result,(1.2,0.,'TRACKING'))
        self.assertEqual(t.gap_open_timeouts,1)
        self.assertEqual(call(t,.90,9_100_000_000),(1.2,0.,'TRACKING'))
        t=SingleTargetOvertakeTrial(10)
        for i in range(40):call(t,.90,1_000_000_000+i*100_000_000)
        call(t,.90,5_000_000_000,age=.30)
        self.assertIsNone(t.stall_since);self.assertIsNone(t.gap_open_since);self.assertIsNone(t.path)
        for i in range(40):self.assertEqual(call(t,.90,5_100_000_000+i*100_000_000),(1.2,0.,'TRACKING'))
        self.assertEqual(t.gap_open_attempts,0)
        # Rejected native commands must interrupt the five-second clock.
        t=SingleTargetOvertakeTrial(10)
        for i in range(40):call(t,.90,1_000_000_000+i*100_000_000)
        t.confirm_command(False,0.,'COMMAND_REJECTED',.10)
        self.assertIsNone(t.stall_since)
        for i in range(40):self.assertEqual(call(t,.90,5_000_000_000+i*100_000_000),(1.2,0.,'TRACKING'))
        self.assertEqual(t.gap_open_attempts,0)
        # Long-current entry fit is missing at .90 m/s, but deceleration can
        # still be triggered on the shorter observed current guide after 5 s.
        t=SingleTargetOvertakeTrial(10)
        for i in range(51):result=call(t,1.10,1_000_000_000+i*100_000_000,previous=.90,short=True)
        self.assertEqual(t.reason,'GAP_OPEN_FOR_OVERTAKE')
        self.assertAlmostEqual(result[0],.82);self.assertEqual(t.started,0)
        # A safe observed candidate is used promptly; no mandatory 5 s delay.
        t=SingleTargetOvertakeTrial(10);call(t,1.40)
        self.assertEqual(t.phase,'CHANGING');self.assertEqual(t.gap_open_attempts,0)
        # A candidate cubic can be safe while the actual steering arc is not.
        t=SingleTargetOvertakeTrial(10);result=call(t,1.70,previous=1.,extra=((.60,-.15),))
        self.assertGreaterEqual(t.candidate_obstacle_clearance,.13)
        self.assertLess(t.command_arc_clearance,.13)
        self.assertEqual(t.arc_blocked_frames,1);self.assertIsNone(t.path)
        self.assertEqual(result[0],0.)
        # Keep the prior single-target entry policy unchanged.
        t=SingleTargetOvertakeTrial(1)
        self.assertEqual(call(t,.90),(1.2,0.,'TRACKING'));self.assertEqual(t.gap_open_attempts,0)
    def test_fleet_front_conflict_reused_only_within_frame(self):
        import single_target_overtake_trial as o
        from c1_follow_guard import C1FollowGuard
        x=np.linspace(.30,2.4,100);follow=np.column_stack((x,np.zeros_like(x)))
        def guide(y):return dict(points_xy_m=np.column_stack((x-.1285,np.full_like(x,y))).tolist())
        yellow=np.vstack((line(-.225,.20,1.55),line(.675,.20,1.55)))
        g=C1FollowGuard();g.valid=True
        g.points=np.column_stack((np.full(9,1.4),np.linspace(-.125,.125,9)))
        t=o.SingleTargetOvertakeTrial(10)
        def run(stamp):
            return t.update(1.2,0.,'TRACKING',stamp=stamp,wide=[guide(0.),guide(.45)],
                            follow=follow,yellow=yellow,guard=g,age=.05,delta=.05,previous_speed=.45)
        with patch.object(o,'observed_front_conflict',wraps=o.observed_front_conflict) as query:
            v,w,state=run(1_000_000_000)
            self.assertEqual(query.call_count,1);self.assertEqual(t.phase,'CHANGING')
            self.assertGreater(v,0.);self.assertGreater(w,0.)
        # A blocked adjacent guide is not confused with an insufficient gap.
        t=o.SingleTargetOvertakeTrial(10)
        g.points=np.vstack((g.points,[[1.2,.45]]))
        self.assertEqual(run(1_000_000_000),(1.2,0.,'TRACKING'))
        self.assertEqual(t.entry_block_reason,'NO_SAFE_ADJACENT')
        self.assertIn('OBSERVED_ADJACENT_OBSTACLE',t.entry_candidate_rejection_counts)
        t=o.SingleTargetOvertakeTrial(10)
        g.points=np.column_stack((np.full(9,.90),np.linspace(-.125,.125,9)))
        # Isolate the gap classification from the separately validated
        # swept transition in this synthetic branch test.
        with patch.object(t,'safe',return_value=True):
            self.assertEqual(run(1_000_000_000),(1.2,0.,'TRACKING'))
        self.assertEqual(t.entry_block_reason,'FRONT_GAP_TOO_SHORT')

    def test_shadow_prefix_never_changes_the_actual_command(self):
        from single_target_overtake_trial import SingleTargetOvertakeTrial,local_entry_guides,guides
        from c1_follow_guard import C1FollowGuard
        x=np.linspace(.30,2.35,200);nx=np.linspace(.30,1.05,80)
        follow=np.column_stack((x,np.zeros_like(x)))
        def guide(x,y):return dict(points_xy_m=np.column_stack((x-.1285,np.broadcast_to(y,x.shape))).tolist())
        y=-.45-.50*np.clip((x-2.10)/.25,0,1)**2
        wide=[guide(x,0.),guide(x,y)];near=[guide(nx,0.),guide(nx,-.45)]
        yellow=np.vstack((line(.225,.2,1.55),line(-.675,.2,1.55)))
        g=C1FollowGuard();g.valid=True
        g.points=np.column_stack((np.full(9,1.70),np.linspace(-.125,.125,9)))
        def run(flag,near_input=near,age=.05):
            t=SingleTargetOvertakeTrial(10,shadow_prefix=flag)
            command=t.update(1.2,0.,'TRACKING',stamp=1_000_000_000,wide=wide,near=near_input,
                             follow=follow,yellow=yellow,guard=g,age=age,delta=.05,previous_speed=1.2)
            return t,command
        baseline,base=run(False);t,out=run(True)
        self.assertEqual(out,base)
        self.assertEqual(t.phase,baseline.phase)
        self.assertEqual(t.reason,baseline.reason)
        self.assertIsNone(t.path);self.assertEqual(t.started,0)
        self.assertEqual(t.entry_shadow_status,'FORWARD_GEOMETRY_ONLY_REAR_UNKNOWN')
        self.assertEqual(run(True,near_input=[])[0].entry_shadow_status,'NO_CORROBORATED_PREFIX')
        self.assertIsNone(run(True,age=.30)[0].entry_shadow_status)
        g.points=np.vstack((g.points,[[1.,-.45]]))
        self.assertNotEqual(run(True)[0].entry_shadow_status,'FORWARD_GEOMETRY_ONLY_REAR_UNKNOWN')
        with self.assertRaises(ValueError):SingleTargetOvertakeTrial(3,shadow_prefix=True)

    def test_single_target_trial_selects_clear_adjacent_guide(self):
        from c1_follow_guard import C1FollowGuard
        from single_target_overtake_trial import SingleTargetOvertakeTrial
        x=np.linspace(.30,2.4,100)
        def guide(y):return dict(points_xy_m=np.column_stack((x-.1285,np.full_like(x,y))).tolist())
        follow=np.column_stack((x,np.zeros_like(x)))
        yx=np.linspace(.2,1.55,100)
        yellow=np.vstack([np.column_stack((yx,np.full_like(yx,y))) for y in (-.225,.675)])
        g=C1FollowGuard();g.valid=True
        g.points=np.column_stack((np.full(9,2.3),np.linspace(-.125,.125,9)))
        def call(t,age=.05,previous=.8,stamp=1000000000):
            return t.update(1.2,0.,'TRACKING',stamp=stamp,wide=[guide(0.),guide(.45)],
                    follow=follow,yellow=yellow,guard=g,age=age,delta=.05,previous_speed=previous)
        t=SingleTargetOvertakeTrial();v,w,state=call(t)
        self.assertEqual(t.phase,'CHANGING');self.assertGreater(v,0.);self.assertGreater(w,0.)
        self.assertEqual(call(t,.25),(0.,0.,'OVERTAKE_WAIT'))
        t=SingleTargetOvertakeTrial();g.points=np.vstack((g.points,[[1.2,.45]]))
        self.assertEqual(call(t),(1.2,0.,'TRACKING'));self.assertEqual(t.phase,'FOLLOW')
        g.points=np.column_stack((np.full(9,2.3),np.linspace(-.125,.125,9)))
        t=SingleTargetOvertakeTrial();v,w,state=call(t,previous=3.)
        self.assertEqual(t.phase,'PREPARE');self.assertLessEqual(v,t.ENTRY_SPEED);self.assertEqual(w,0.)
        for i in range(1,6):
            v,w,state=call(t,previous=t.ENTRY_SPEED,stamp=1000000000+i*100000000)
            self.assertEqual(t.phase,'PREPARE');self.assertEqual(w,0.)
    def test_overtake_generation_requires_front_and_available_adjacent(self):
        from c1_follow_guard import C1FollowGuard
        from single_target_overtake_trial import SingleTargetOvertakeTrial
        from unittest.mock import patch
        x=np.linspace(.30,2.4,100);follow=np.column_stack((x,np.zeros_like(x)))
        def guide(y):return dict(points_xy_m=np.column_stack((x-.1285,np.full_like(x,y))).tolist(),length_m=2.)
        yx=np.linspace(.20,1.55,100)
        yellow=np.vstack([np.column_stack((yx,np.full_like(yx,y))) for y in (-.225,.675)])
        front=np.column_stack((np.full(9,2.3),np.linspace(-.12,.12,9)))
        g=C1FollowGuard();g.valid=True
        def call(points,wide):
            t=SingleTargetOvertakeTrial();g.points=points
            result=t.update(1.2,0.,'TRACKING',stamp=1000000000,wide=wide,near=wide,
                follow=follow,yellow=yellow,guard=g,age=.05,delta=.05,previous_speed=.8)
            return t,result
        with patch('single_target_overtake_trial.transition',side_effect=AssertionError('unnecessary transition')):
            for points,wide in ((np.empty((0,2)),[guide(0.),guide(.45)]),
                                (np.array([[2.3,.45]]),[guide(0.),guide(.45)]),
                                (np.array([[-.4,0.]]),[guide(0.),guide(.45)]),
                                (front,[guide(0.)]),
                                (np.vstack((front,[[1.2,.45]])),[guide(0.),guide(.45)])):
                t,result=call(points,wide)
                self.assertEqual(result,(1.2,0.,'TRACKING'))
                self.assertEqual(t.started,0);self.assertIsNone(t.path)
        t,result=call(front,[guide(0.),guide(.45)])
        self.assertEqual(t.phase,'CHANGING');self.assertEqual(t.candidate_generated,1)
        self.assertIsNotNone(t.path);self.assertGreater(result[0],0.)
    def test_single_target_return_requires_observed_side_then_progress(self):
        from c1_follow_guard import C1FollowGuard
        from single_target_overtake_trial import SingleTargetOvertakeTrial
        t=SingleTargetOvertakeTrial();t.phase='PASSING';t.last_fit=(0.,0.);t.side=1
        g=C1FollowGuard();g.valid=True
        def call(i,shift=0.,short=False):
            x=np.linspace(.30,.96 if short else 2.4,100)
            def guide(y):return dict(points_xy_m=np.column_stack((x-.1285,np.full_like(x,y))).tolist())
            yx=np.linspace(.2,1.55,100)
            yellow=np.vstack([np.column_stack((yx,np.full_like(yx,y+shift))) for y in (-.675,.225)])
            p=[guide(shift),guide(-.45+shift)]
            result=t.update(1.85,0.,'TRACKING',stamp=i*100000000,wide=[] if short else p,
                    near=p if short else [],follow=np.column_stack((x,np.full_like(x,shift-.45 if t.phase=='RETURNING' else shift))),yellow=yellow,guard=g,age=.05,delta=.05,
                    previous_speed=1.85)
            t.confirm_command(True,result[0],result[2],.1)
            return result
        for i in range(1,12):
            g.seq=i;self.assertGreater(call(i)[0],0.)
        self.assertEqual(t.phase,'PASSING');self.assertIsNone(t.front_proxy)
        g.seq=12;self.assertGreater(call(12)[0],0.)
        g.points=np.array([[.10,-.45],[.12,-.45],[.14,-.45]])
        for i in (13,14):
            g.seq=i;call(i)
        self.assertGreaterEqual(t.side_scans,2)
        g.points=np.empty((0,2))
        i=15
        while t.phase=='PASSING' and i<60:
            g.seq=i;call(i);i+=1
        self.assertEqual(t.phase,'RETURNING');self.assertEqual(t.return_started,1)
        for shift in (.10,.20,.30,.39,.41,.42,.43,.44,.45,.45,.45,.45,.45):
            g.seq=i;call(i,shift);i+=1
        self.assertEqual(t.return_completed,1)
        self.assertIn(t.phase,('RETURN_COMPLETE','FOLLOW'))
        self.assertFalse(t.evidence()['return_allowed'])
    def test_merge_handoff_follows_current_path_and_keeps_collision_gate(self):
        from c1_follow_guard import C1FollowGuard
        from single_target_overtake_trial import SingleTargetOvertakeTrial
        t=SingleTargetOvertakeTrial();t.phase='PASSING';t.last_fit=(0.,0.);t.side=1
        g=C1FollowGuard();g.valid=True
        x=np.linspace(.30,2.3,100)
        follow=np.column_stack((x,np.zeros_like(x)))
        def guide(y):return dict(points_xy_m=np.column_stack((x-.1285,np.full_like(x,y))).tolist())
        yx=np.linspace(.2,1.55,100)
        yellow=np.vstack([np.column_stack((yx,np.full_like(yx,y))) for y in (-.675,.225)])
        def call(i,wide,valid=True):
            return t.update(1.2 if valid else 0.,0.,'TRACKING' if valid else 'CENTRAL_PATH_UNCERTAIN',
                stamp=i*100000000,wide=wide,follow=follow if valid else None,yellow=yellow,
                guard=g,age=.05,delta=.05,previous_speed=1.2)
        # No parallel lane at merge; maintain the camera's current guide.
        self.assertEqual(call(1,[guide(0.)]),(1.2,0.,'TRACKING'))
        self.assertEqual(t.phase,'MERGE_FOLLOW')
        self.assertEqual(t.return_completed,0)
        # Front obstacle does not authorize arbitrary acceleration or lateral jump.
        g.points=np.array([[.48,0.]])
        v,w,state=call(2,[guide(0.)])
        self.assertEqual(g.apply(v,w,state,.05,.05,follow,1.2),(0.,0.,'LIDAR_OBSTACLE_STOP'))
        self.assertEqual(call(3,[],False),(0.,0.,'CENTRAL_PATH_UNCERTAIN'))
        g.points=np.empty((0,2))
        self.assertEqual(call(4,[guide(0.)]),(1.2,0.,'TRACKING'))
        # Only stable parallel lanes allow a new overtaking decision.
        for i in range(5,9):
            call(i,[guide(0.),guide(-.45)])
            self.assertEqual(t.phase,'MERGE_FOLLOW')
        for i in range(9,12):call(i,[guide(0.),guide(-.45)])
        self.assertEqual(t.phase,'FOLLOW');self.assertEqual(t.merge_released,1)
    def test_aligned_multi_target_handoff_removes_unnecessary_crawl(self):
        from c1_follow_guard import C1FollowGuard
        from single_target_overtake_trial import aligned_base_handoff
        x=np.linspace(.30,2.3,100);follow=np.column_stack((x,np.zeros_like(x)))
        yx=np.linspace(.2,1.55,100)
        yellow=np.vstack([np.column_stack((yx,np.full_like(yx,y))) for y in (-.225,.675)])
        g=C1FollowGuard();g.valid=True
        result=aligned_base_handoff(1.2,0.,'TRACKING',follow,(0.,0.),yellow,g,.6)
        self.assertIsNotNone(result);self.assertAlmostEqual(result[0],1.2)
        self.assertIsNone(aligned_base_handoff(1.2,0.,'TRACKING',follow,(.12,0.),yellow,g,.6))
        self.assertIsNone(aligned_base_handoff(1.2,0.,'TRACKING',follow[:10],(0.,0.),yellow,g,.6))
        self.assertIsNone(aligned_base_handoff(1.2,0.,'TRACKING',follow,(0.,0.),yellow,g,2.0))
        g.points=np.array([[.90,.20]])
        self.assertIsNone(aligned_base_handoff(1.2,0.,'TRACKING',follow,(0.,0.),yellow,g,.6))
    def test_pose_recovery_requires_continuous_fresh_progress(self):
        from track100m_trial import PoseRecoveryGate
        g=PoseRecoveryGate()
        self.assertEqual(g.update(0.,True,10_000_000,1_000_000_000),'READY')
        self.assertEqual(g.update(.1,True,151_000_000,1_000_000_000),'WAIT')
        # Repeated isolated arrivals cannot restart the timeout budget.
        for i in range(1,10):
            t=.1+i*.18
            self.assertEqual(g.update(t,True,5_000_000,1_000_000_000+i*1_000_000),'WAIT')
            self.assertEqual(g.update(t+.05,True,151_000_000,1_000_000_000+i*1_000_000),'WAIT')
        self.assertEqual(g.update(2.11,True,5_000_000,2_000_000_000),'TIMEOUT')
        g=PoseRecoveryGate()
        self.assertEqual(g.update(0.,False,0,0),'WAIT')
        for i in range(6):
            self.assertEqual(g.update(.1+i*.04,True,5_000_000,1_000_000_000+i*20_000_000),'WAIT')
        self.assertEqual(g.update(.37,True,5_000_000,1_140_000_000),'RECOVERED')
        self.assertEqual(g.update(.38,True,149_000_000,1_140_000_000),'READY')
    def test_predicted_lateral_margin_and_sensor_pause(self):
        from c1_follow_guard import C1FollowGuard,swept_gap
        from single_target_overtake_trial import SingleTargetOvertakeTrial
        g=C1FollowGuard();g.valid=True;g.points=np.array([[1.2,.20]])
        self.assertIsNone(swept_gap(g.points,0.,2.))
        self.assertIsNotNone(swept_gap(g.points,0.,2.,lateral_pad=.125))
        self.assertEqual(g.apply(.8,0.,'TRACKING',.05,.05,previous_speed=1.5),
                         (0.,0.,'LIDAR_OBSTACLE_STOP'))
        g.points=np.array([[1.2,.325]])
        self.assertEqual(g.apply(.8,0.,'TRACKING',.05,.05,previous_speed=1.5),
                         (.8,0.,'TRACKING'))
        t=SingleTargetOvertakeTrial(target_count=3)
        t.phase='CHANGING';t.last_stamp=1000000000
        t.path=np.array([[0.,0.],[1.,.45]])
        t.last_fit=(.45,0.);t.front_proxy=-1.;t.completion_pending=True;t.centered_time=.34
        t.pause_for_sensor_loss()
        self.assertEqual(t.phase,'MERGE_FOLLOW');self.assertIsNone(t.path)
        self.assertIsNone(t.front_proxy);self.assertIsNone(t.last_fit)
        self.assertFalse(t.completion_pending);self.assertEqual(t.centered_time,0.)
        t.confirm_command(True,1.,'TRACKING',.1)
        self.assertEqual(t.changed,0)
    def test_observed_side_clearance_stops_even_without_forward_conflict(self):
        from c1_follow_guard import C1FollowGuard
        g=C1FollowGuard();g.valid=True
        g.points=np.array([[.10,.17]])
        self.assertEqual(g.apply(.6,0.,'TRACKING',.05,.05),(0.,0.,'LIDAR_OBSTACLE_STOP'))
        self.assertEqual(g.near_stops,1)
        self.assertAlmostEqual(g.near_clearance,.0755)
        g.points=np.array([[.10,.35]])
        self.assertEqual(g.apply(.6,0.,'TRACKING',.05,.05),(.6,0.,'TRACKING'))
        g.points=np.empty((0,2))
        self.assertEqual(g.apply(.6,0.,'TRACKING',.25,.05),(0.,0.,'LIDAR_UNAVAILABLE'))
    def test_merge_does_not_reject_ordinary_curved_path(self):
        from c1_follow_guard import C1FollowGuard
        from single_target_overtake_trial import SingleTargetOvertakeTrial
        t=SingleTargetOvertakeTrial();t.phase='MERGE_FOLLOW'
        g=C1FollowGuard();g.valid=True
        # Current base controller has accepted a curved, short near recovery
        # path; old maneuver-specific start/monotonicity restrictions rejected it.
        a=np.array([[.14,.03],[.22,.04],[.30,.06],[.34,.10],[.33,.15]])
        x=np.linspace(.20,1.4,60)
        yellow=np.vstack([np.column_stack((x,np.full_like(x,y))) for y in (-.225,.225)])
        def call(i,v=.4,state='TRACKING',follow=a):
            return t.update(v,.12 if v else 0.,state,stamp=1000000000+i*100000000,
                wide=[],follow=follow,yellow=yellow,guard=g,age=.05,delta=.05,previous_speed=.4)
        self.assertEqual(call(1),(.4,.12,'TRACKING'))
        self.assertEqual(call(2,0.,'CENTRAL_PATH_UNCERTAIN',None),(0.,0.,'CENTRAL_PATH_UNCERTAIN'))
        self.assertEqual(call(3,follow=None),(0.,0.,'OVERTAKE_WAIT'))
        self.assertEqual(call(4),(.4,.12,'TRACKING'))
        self.assertIsNone(t.path);self.assertEqual(t.started,0)
    def test_multi_target_never_uses_single_target_return_proxy(self):
        from c1_follow_guard import C1FollowGuard
        from single_target_overtake_trial import SingleTargetOvertakeTrial
        x=np.linspace(.30,2.3,100);follow=np.column_stack((x,np.zeros_like(x)))
        def guide(y):return dict(points_xy_m=np.column_stack((x-.1285,np.full_like(x,y))).tolist())
        yx=np.linspace(.20,1.55,100)
        yellow=np.vstack([np.column_stack((yx,np.full_like(yx,y))) for y in (-.675,.225)])
        g=C1FollowGuard();g.valid=True
        for count in (2,3):
            t=SingleTargetOvertakeTrial(target_count=count);t.phase='PASSING';t.side=1
            t.side_scans=3;t.front_proxy=-1.
            result=t.update(1.5,0.,'TRACKING',stamp=1000000000,
                wide=[guide(0.),guide(-.45)],follow=follow,yellow=yellow,guard=g,
                age=.05,delta=.05,previous_speed=1.5)
            self.assertEqual(result,(1.5,0.,'TRACKING'))
            self.assertEqual(t.phase,'FOLLOW');self.assertIsNone(t.path)
            self.assertEqual(t.return_started,0);self.assertIsNone(t.front_proxy)
            self.assertEqual(t.evidence()['return_progress_source'],'DISABLED_MULTI_TARGET')
    def test_passing_hands_steering_to_base_and_requires_matching_path(self):
        from c1_follow_guard import C1FollowGuard
        from single_target_overtake_trial import SingleTargetOvertakeTrial,base_matches,recover_local_guide
        t=SingleTargetOvertakeTrial();t.phase='PASSING';t.last_fit=(0.,0.);t.side=1
        g=C1FollowGuard();g.valid=True
        x=np.linspace(.30,2.3,100);follow=np.column_stack((x,np.zeros_like(x)))
        def guide(y):return dict(points_xy_m=np.column_stack((x-.1285,np.full_like(x,y))).tolist())
        yx=np.linspace(.2,1.55,100)
        yellow=np.vstack([np.column_stack((yx,np.full_like(yx,y))) for y in (-.675,.225)])
        self.assertTrue(base_matches(follow,(0.,0.)))
        self.assertFalse(base_matches(follow,(.45,0.)))
        self.assertEqual(t.update(2.5,.1,'TRACKING',stamp=1000000000,wide=[guide(0.),guide(-.45)],
            follow=follow,yellow=yellow,guard=g,age=.05,delta=.05,previous_speed=2.4),(2.5,.1,'TRACKING'))
        self.assertIsNone(t.path);self.assertEqual(t.base_handoff_frames,1)
        self.assertEqual(t.reason,'PASSING_BASE_TRACKING')
        short_x=np.linspace(.30,.82,30)
        def short(y):return dict(points_xy_m=np.column_stack((short_x-.1285,np.full_like(short_x,y))).tolist())
        self.assertIsNotNone(recover_local_guide([short(.02)],[],(0.,0.)))
        self.assertIsNone(recover_local_guide([short(.05),short(-.05)],[],(0.,0.)))
    def test_maneuver_loss_recovery_is_current_and_guarded(self):
        from c1_follow_guard import C1FollowGuard
        from single_target_overtake_trial import SingleTargetOvertakeTrial,safe_base_recovery
        g=C1FollowGuard();g.valid=True
        x=np.linspace(.30,.95,60)
        a=np.column_stack((x,.04*x*x))
        guide=dict(points_xy_m=(a-[.1285,0.]).tolist(),length_m=.66)
        yx=np.linspace(.20,1.4,90)
        yellow=np.vstack([np.column_stack((yx,np.full_like(yx,y))) for y in (-.35,.55)])
        def call(t,near,stamp=1000000000):
            return t.update(0.,0.,'CENTRAL_PATH_UNCERTAIN',stamp=stamp,wide=[],
                near=near,follow=None,yellow=yellow,guard=g,age=.05,delta=.05,previous_speed=0.)
        def trial():
            t=SingleTargetOvertakeTrial();t.phase='CHANGING';t.side=1;t.last_fit=(-.3447,.7448)
            return t
        self.assertIsNotNone(safe_base_recovery(.3,.02,'TRACKING',a,yellow,g,0.))
        t=trial();v,w,state=call(t,[guide])
        self.assertGreater(v,0.);self.assertEqual(t.phase,'MERGE_FOLLOW')
        self.assertEqual(t.changed,0);self.assertEqual(t.near_abort_frames,1)
        self.assertIsNotNone(t.recovery_follow)
        t=trial();self.assertEqual(call(t,[])[0],0.)
        t=trial();self.assertEqual(call(t,[guide,guide])[0],0.)
        g.points=np.array([[.48,0.]])
        t=trial();self.assertEqual(call(t,[guide])[0],0.)
        self.assertEqual(t.near_abort_frames,0)
    def test_blocked_candidate_releases_override_without_bypassing_brake(self):
        from c1_follow_guard import C1FollowGuard
        from single_target_overtake_trial import SingleTargetOvertakeTrial
        x=np.linspace(.30,2.3,100);follow=np.column_stack((x,np.zeros_like(x)))
        def guide(y):return dict(points_xy_m=np.column_stack((x-.1285,np.full_like(x,y))).tolist(),length_m=2.)
        yx=np.linspace(.20,1.55,90)
        yellow=np.vstack([np.column_stack((yx,np.full_like(yx,y))) for y in (-.225,.675)])
        g=C1FollowGuard();g.valid=True
        def trial():
            t=SingleTargetOvertakeTrial();t.phase='CHANGING';t.side=1;t.last_fit=(.45,0.)
            return t
        def call(t,i,v=.4,state='TRACKING',prev=0.):
            return t.update(v,0.,state,stamp=1000000000+i*100000000,wide=[guide(0.),guide(.45)],
                near=[],follow=follow,yellow=yellow,guard=g,age=.05,delta=.05,previous_speed=prev)
        # Candidate collides with an adjacent object, but base lane is clear.
        g.points=np.array([[1.5,.45]])
        t=trial();v,w,state=call(t,0)
        self.assertGreater(v,0.);self.assertEqual(t.phase,'MERGE_FOLLOW')
        self.assertEqual(t.blocked_aborts,1);self.assertEqual(t.changed,0);self.assertIsNone(t.path)
        # Neither path is safe: cancel the latched maneuver at rest only.
        g.points=np.array([[1.5,.45],[.48,0.]])
        t=trial()
        for i in range(5):
            self.assertEqual(call(t,i)[0],0.)
        self.assertEqual(t.phase,'MERGE_FOLLOW');self.assertEqual(t.changed,0)
        v,w,state=call(t,5)
        self.assertEqual(g.apply(v,w,state,.05,.05,follow,0.)[0],0.)
        g.points=np.empty((0,2))
        self.assertGreater(call(t,6)[0],0.)
    def test_recovery_confirms_target_identity_not_abort_or_original_lane(self):
        from c1_follow_guard import C1FollowGuard
        from single_target_overtake_trial import SingleTargetOvertakeTrial,lane_signature
        x=np.linspace(.30,2.3,100);yx=np.linspace(.20,1.55,90)
        follow=np.column_stack((x,np.zeros_like(x)))
        def guide(y):return dict(points_xy_m=np.column_stack((x-.1285,np.full_like(x,y))).tolist(),length_m=2.)
        def yellow(lo,hi):return np.vstack([np.column_stack((yx,np.full_like(yx,y))) for y in (lo,hi)])
        initial=yellow(-.225,.675)
        g=C1FollowGuard();g.valid=True
        def trial():
            t=SingleTargetOvertakeTrial();t.phase='CHANGING';t.side=1;t.last_stamp=1000000000
            t.target_signature=lane_signature(initial,(.45,0.))
            self.assertIsNotNone(t.target_signature)
            t.merge_follow(.4,0.,'TRACKING',follow,initial,g,'MANEUVER_ABORT_BASE_TRACKING')
            self.assertEqual(t.changed,0)
            return t
        def call(t,i,correct=True,accepted=True,shrink=False):
            y=yellow(-.675,.225) if correct else initial
            if shrink:y=yellow(-.225,.225)
            p=[guide(0.),guide(-.45 if correct else .45)] if not shrink else [guide(0.)]
            v,w,state=t.update(.8,0.,'TRACKING',stamp=1000000000+i*100000000,wide=p,near=p,
                follow=follow,yellow=y,guard=g,age=.05,delta=.05,previous_speed=.8)
            t.confirm_command(accepted,v,state,.1)
        t=trial()
        for i in range(1,5):call(t,i,correct=False)
        self.assertEqual(t.changed,0)
        for i in range(5,9):call(t,i,accepted=False)
        self.assertEqual(t.changed,0)
        for i in range(9,13):call(t,i)
        self.assertEqual(t.changed,1);self.assertEqual(t.recovered_changes,1)
        self.assertEqual(t.phase,'PASSING')
        t=trial();call(t,1,shrink=True)
        self.assertEqual(t.recovery_identity_expired,1);self.assertIsNone(t.pending_signature)
        self.assertEqual(t.changed,0)
        t=trial();call(t,26)
        self.assertIsNone(t.pending_signature);self.assertEqual(t.changed,0)
    def test_completion_requires_accepted_motion_and_stable_identity(self):
        from single_target_overtake_trial import SingleTargetOvertakeTrial
        t=SingleTargetOvertakeTrial();t.phase='CHANGING'
        for _ in range(8):
            t.completion_pending=False;t.confirm_command(True,1.,'TRACKING',.1)
        self.assertEqual(t.changed,0)
        t.completion_pending=True
        for _ in range(8):t.confirm_command(False,1.,'TRACKING',.1)
        self.assertEqual(t.changed,0)
        for _ in range(3):t.confirm_command(True,1.,'TRACKING',.1)
        self.assertEqual(t.changed,0)
        t.confirm_command(True,0.,'OVERTAKE_WAIT',.1)
        self.assertEqual(t.changed,0)
        for _ in range(4):t.confirm_command(True,1.,'TRACKING',.1)
        self.assertEqual(t.changed,1);self.assertEqual(t.phase,'PASSING')
    def test_rear_encounter_retains_fast_approach_and_reduces_cruise(self):
        from enable_moving_target import encounter_specs
        blue,yellow=encounter_specs()
        self.assertEqual(blue,(1,0,12.,4.5,None))
        self.assertEqual(yellow,(2,1,-4.,12.,(8.,4.,3.5)))
        _,_,_,initial,(hold,ramp,cruise)=yellow
        # Nominal scripted travel with no traffic-induced slowing, using
        # the same observed wall/sim duration from the completed trial.
        duration=139.33
        travel=(initial*hold+(initial+cruise)*ramp/2+cruise*(duration-hold-ramp))/3.6
        self.assertLess(travel,170.)
    def test_rear_target_selects_distinct_guide_when_middle_coincides(self):
        from enable_moving_target import distinct_rear_guide
        # Near the actual track's start, right and mid slots coincide.
        arc=[0.,90.,100.]
        right=('right',None,arc,[(0.,0.),(-10.,0.),(0.,0.)])
        mid=('mid',None,arc,[(0.,0.),(-10.,0.),(0.,0.)])
        left=('left',None,arc,[(0.,.45),(-10.,.45),(0.,.45)])
        to_arc=lambda path,s:s%100.
        self.assertEqual(distinct_rear_guide([right,mid,left],-4.,to_arc)[0],'left')
        with self.assertRaises(ValueError):
            distinct_rear_guide([right,mid,mid],-4.,to_arc)
    def test_all_target_pass_requires_ahead_then_alongside_then_behind(self):
        from evaluate_moving_traffic import forward_pass_events
        self.assertEqual(forward_pass_events([-4,-3,-2,-1],[0,0,0,0]),(0,False))
        self.assertEqual(forward_pass_events([-4,0,2,1,.2,-.2,-1],[0,1,0,0,1,1,0]),(1,True))
        self.assertEqual(forward_pass_events([3,1,0,-1],[0,0,0,0]),(0,True))
        self.assertEqual(forward_pass_events([3,1,0,-1],[0,0,1,0]),(1,True))
    def test_closed_loop_progress_rejects_wrap_as_extra_lap(self):
        from evaluate_moving_traffic import lap_progress
        np.testing.assert_allclose(lap_progress([98,99,0,1,0,99],100),[0,1,2,3,2,1])
    def test_moving_traffic_clearance_geometry(self):
        from evaluate_moving_traffic import separation
        self.assertAlmostEqual(separation(0,0,0,.5985,0,0,.3785,.1215,.125),.10)
        self.assertLess(separation(0,0,0,.55,0,0,.3785,.1215,.125),.10)
        self.assertAlmostEqual(separation(0,0,0,0,.45,0,.3785,.1215,.125),.2305)
    def test_r11_c1_self_occlusion_and_launch_ramp(self):
        from c1_follow_guard import C1FollowGuard,SIM_MASK
        from c1_tracking import blocked
        a=(-math.pi,2*math.pi/500)
        g=C1FollowGuard()
        mask=np.array([blocked(a[0]+i*a[1],SIM_MASK) for i in range(500)])
        self.assertGreater(mask.sum(),200)
        self.assertFalse(mask[250])
        r=np.full(500,np.inf);r[mask]=-np.inf
        # Modelled self occlusion is unknown, not a corrupt external scan.
        g.ingest(1,1000000000,a,r)
        self.assertTrue(g.valid);self.assertEqual(g.bad_count,0)
        self.assertEqual(g.apply(.025,0.,'TRACKING',.05,.05),(.025,0.,'TRACKING'))
        # Same below-minimum return in front remains a stop.
        r[250]=-np.inf;g.ingest(2,1100000000,a,r)
        self.assertFalse(g.valid);self.assertEqual(g.near_invalid_count,1)
        self.assertEqual(g.apply(.025,0.,'TRACKING',.05,.05),(0.,0.,'LIDAR_UNAVAILABLE'))
        # A farther observed surface in preview must not block a tiny
        # initial ramp command if the computed permissible cap is higher.
        r[250]=.50;g.ingest(3,1200000000,a,r)
        self.assertTrue(g.valid)
        v,w,state=g.apply(.025,0.,'TRACKING',.05,.05)
        self.assertGreater(g.cap,.05)
        self.assertEqual((v,w,state),(.025,0.,'TRACKING'))
        # Actual close frontal obstacle still stops.
        r[250]=.18;g.ingest(4,1300000000,a,r)
        self.assertEqual(g.apply(.025,0.,'TRACKING',.05,.05),(0.,0.,'LIDAR_OBSTACLE_STOP'))
    def test_r12_preserves_steering_and_earlier_confirmed_speed(self):
        def p(end):
            x=np.linspace(.29,end,120)
            return dict(points_xy_m=np.column_stack((x,np.zeros_like(x))).tolist(),length_m=end-.29)
        near=p(.95);wide=p(3.3)
        for off in (0.,.01,.04):
            self.assertEqual(straight_curvature(off,.03,1.2,12),straight_curvature(off,.03,1.2,11))
        for boundary in (False,True):
            c=BranchControl(Stage71Controller(refine=12),enhanced=True)
            for i in range(1,90):
                v,w,state=c.update([near],MAX_SPEED,[wide],i*17_000_000,boundary_visible=boundary)
                self.assertLessEqual(v,MAX_SPEED+1e-9)
            self.assertEqual(c.base.early_normal_entries,1 if boundary else 0)
            self.assertEqual(c.base.early_fast_entries,1 if boundary else 0)
    def test_single_traffic_fixture(self):
        from single_traffic_fixture import append_target
        world=E.fromstring('<world><model name="tt02_bumperless"><pose>0 0 .0355 0 0 0</pose><link name="base"><sensor name="cam"/></link><plugin name="drive"/></model></world>')
        car=world.find('model')
        meta=append_target(world,car,[(5.,.45,-.675,.675,5.,0.,5.,.45,5.,.9)],'adjacent')
        self.assertEqual(meta['rear_axle_pose'][:2],[5.,.45])
        self.assertEqual(len(world.findall('model')),2)
        self.assertIsNone(world.find("model[@name='traffic_1']/plugin"))
        self.assertIsNone(world.find("model[@name='traffic_1']//sensor"))
        self.assertIsNotNone(car.find('plugin'))
        other=world.find("model[@name='traffic_1']")
        self.assertEqual(other.findtext('link/collision/geometry/box/size'),'.500 .250 .300')
        self.assertEqual(other.findtext('link/visual/material/diffuse'),'.8 .15 .1 1')
        self.assertEqual(len(other.findall('link/visual')),5)
        self.assertAlmostEqual(meta['front_extent_m'],.3785)
        self.assertAlmostEqual(meta['rear_extent_m'],.1215)
        self.assertAlmostEqual(meta['half_width_m'],.125)
        self.assertEqual(meta['target_source_sha'],'0328dcf92a0884a2efe62e1c8d35a56d92f332f8')
    def test_single_traffic_coincident_guide_slots(self):
        from single_traffic_fixture import append_target
        # Actual pinned map initial straight: right and mid coincide;
        # the distinct neighboring guide is stored in the left slot.
        row=(4.997596517845686,0.,-.225,.675,4.997596517845686,0.,4.997596517845686,0.,4.997596517845686,.45)
        for case,expected_y in (('same',0.),('adjacent',.45)):
            world=E.fromstring('<world><model name="tt02_bumperless"><pose>0 0 .0355 0 0 0</pose><link name="base"/></model></world>')
            car=world.find('model')
            meta=append_target(world,car,[row],case)
            self.assertAlmostEqual(meta['rear_axle_pose'][0],row[4])
            self.assertAlmostEqual(meta['rear_axle_pose'][1],expected_y)
            self.assertEqual(len(world.findall('model')),2)
        world=E.fromstring('<world><model name="tt02_bumperless"><pose>0 0 .0355 0 0 0</pose></model></world>')
        with self.assertRaises(ValueError):
            append_target(world,world.find('model'),[row[:8]+(row[4],0.)],'adjacent')
    def test_scan_recovery_requires_distinct_fresh_scans(self):
        from c1_follow_guard import C1FollowGuard,ScanRecoveryGate
        g=C1FollowGuard();g.valid=True;g.seq=1
        gate=ScanRecoveryGate()
        self.assertEqual(gate.update(0.,g,.05,.05),'READY')
        self.assertEqual(gate.update(.1,g,.21,.05),'LOST')
        g.seq=2
        self.assertEqual(gate.update(.2,g,.01,.01),'WAIT')
        self.assertEqual(gate.update(.32,g,.13,.13),'WAIT')
        self.assertEqual(gate.update(.33,g,.21,.05),'LOST')
        g.seq=3
        self.assertEqual(gate.update(.4,g,.01,.01),'WAIT')
        g.seq=4
        self.assertEqual(gate.update(.51,g,.02,.02),'RECOVERED')
        self.assertEqual(gate.update(.52,g,.03,.03),'READY')
        self.assertEqual((gate.events,gate.recovered),(1,1))
    def test_speed6_lateral_returns_require_long_current_straight(self):
        from c1_follow_guard import C1FollowGuard,PaceEligibility,straight_pace_support
        def guide(end,offset=0.,bend=False):
            x=np.linspace(.18,end,100)
            y=np.full_like(x,offset)
            if bend:y+=.15*np.maximum(x-1.,0.)**2
            return dict(points_xy_m=np.column_stack((x,y)).tolist(),length_m=float(end-.18))
        paths=[guide(.95)];wide=[guide(3.2)]
        self.assertTrue(straight_pace_support(paths,wide))
        self.assertFalse(straight_pace_support(paths,[guide(1.5)]))
        self.assertFalse(straight_pace_support(paths,[guide(3.2,bend=True)]))
        self.assertFalse(straight_pace_support(paths,wide+wide))
        g=C1FollowGuard();g.valid=True;gate=PaceEligibility()
        g.points=np.array([[2.5,1.5]])
        for i in range(41):
            g.seq=i//5+1
            result=gate.update(i*20_000_000,g,.04,.04,'FOLLOW',paths,wide)
        self.assertTrue(result)
        self.assertEqual(gate.lateral_ignored_frames,41)
        self.assertFalse(gate.update(820_000_000,g,.04,.04,'FOLLOW',paths,[guide(1.5)]))
        g.points=np.array([[2.5,.7]])
        self.assertFalse(gate.update(840_000_000,g,.04,.04,'FOLLOW',paths,wide))
        g.points=np.array([[.2,1.2]])
        self.assertFalse(gate.update(860_000_000,g,.04,.04,'FOLLOW',paths,wide))
        self.assertEqual(gate.reason,'OBSERVED_TRAFFIC')
    def test_speed6_requires_fresh_quiet_observation(self):
        from c1_follow_guard import C1FollowGuard,PaceEligibility
        g=C1FollowGuard();g.valid=True
        gate=PaceEligibility()
        def tick(i,age=.04,phase='FOLLOW',points=(),delta=.04):
            g.seq=i//5+1
            g.points=np.asarray(points,float).reshape(-1,2)
            return gate.update(i*20_000_000,g,age,delta,phase)
        for i in range(40):self.assertFalse(tick(i))
        self.assertTrue(tick(40))
        self.assertFalse(tick(41,points=[[-.3,.4]]))
        for i in range(42,82):self.assertFalse(tick(i))
        self.assertTrue(tick(82))
        self.assertFalse(tick(83,phase='CHANGING'))
        self.assertFalse(tick(84,age=.18))
        self.assertFalse(tick(85,delta=.18))
        self.assertFalse(tick(100))
        self.assertFalse(tick(101))
    def test_lidar_broad_phase_matches_unpruned_swept_envelope(self):
        from c1_follow_guard import swept_gap,STEP,PAD
        from c1_core import FRONT_EXTENT,REAR_EXTENT,CAR_WIDTH
        rng=np.random.default_rng(57)
        for k in (-1.8,-.4,0.,.4,1.8):
            for horizon in (.5,2.,5.):
                for lateral in (PAD,.125):
                    for _ in range(4):
                        p=rng.uniform([-12.,-12.],[12.,12.],(250,2))
                        s=np.linspace(0.,horizon,max(2,int(math.ceil(horizon/STEP))+1))
                        t=k*s;keep=np.abs(t)<=math.pi/2+1e-9
                        s=s[keep];t=t[keep]
                        x=s if abs(k)<1e-8 else np.sin(t)/k
                        y=np.zeros_like(s) if abs(k)<1e-8 else (1-np.cos(t))/k
                        dx=p[None,:,0]-x[:,None];dy=p[None,:,1]-y[:,None]
                        co=np.cos(t)[:,None];si=np.sin(t)[:,None]
                        u=co*dx+si*dy;z=-si*dx+co*dy
                        hit=((u>=-REAR_EXTENT-PAD)&(u<=FRONT_EXTENT+PAD)&(np.abs(z)<=CAR_WIDTH/2+lateral)).any(axis=1)
                        expected=float(s[np.flatnonzero(hit)[0]]) if hit.any() else None
                        self.assertEqual(swept_gap(p,k,horizon,lateral_pad=lateral),expected)
    def test_speed6_curve_and_yellow_guards(self):
        from stage67_camera_control import curve_speed,CORNER_MAX
        from yellow_envelope_control import supported_correction
        for k in (.35,1.,1.8):
            self.assertGreaterEqual(curve_speed(k,speed6=True),curve_speed(k))
            self.assertLessEqual(curve_speed(k,speed6=True),CORNER_MAX)
        self.assertGreater(curve_speed(1.8,speed6=True),curve_speed(1.8))
        good=np.vstack((line(.30,.15,1.35),line(-.30,.15,1.35)))
        self.assertTrue(supported_correction(good,0.,1.05))
        self.assertFalse(supported_correction(good[good[:,1]>0],0.,1.05))
        self.assertFalse(supported_correction(good[good[:,0]<.65],0.,1.05))
        # Existing overlap/short crawl rejection must remain unchanged.
        for fast in (False,True):
            g=YellowGuard(refine=True,speed6=fast)
            self.assertEqual(g.apply(1.,0.,'TRACKING',line(.05,.20,.30)),(0.,0.,'YELLOW_PATH_UNSAFE'))
            self.assertEqual(g.apply(2.,0.,'TRACKING',good),(2.,0.,'TRACKING'))
    def test_speed6_modest_corner_pace_requires_current_wide_support(self):
        from stage67_camera_control import curve_speed,plan,CORNER_MAX,OBSERVED_PACE_CORNER_MAX
        for k in (-1.8,-1.,.35,1.,1.8):
            old=curve_speed(k,speed6=True)
            raised=curve_speed(k,speed6=True,observed_corner=True)
            self.assertGreaterEqual(raised,old)
            self.assertLessEqual(raised,OBSERVED_PACE_CORNER_MAX)
            self.assertLessEqual(raised,old*1.05+1e-9)
            self.assertEqual(curve_speed(k,observed_corner=True),curve_speed(k))
        self.assertAlmostEqual(OBSERVED_PACE_CORNER_MAX*3.6,7.2)
        self.assertAlmostEqual(CORNER_MAX*3.6,7.)
        self.assertGreater(curve_speed(1.8,speed6=True,observed_corner=True),curve_speed(1.8,speed6=True))
        a=line(0.,.18,.95)
        long=line(0.,.18,2.20)
        short=line(0.,.18,1.05)
        k=1.8
        # Isolate visibility the same way as the live planner: both near and
        # far curvature reports are current, and only unique wide support
        # allows the new pace cap. Braking and end-of-view caps stay in plan.
        with patch('stage67_camera_control.curve_limits',return_value=[(0.,k)]):
            with patch('stage67_camera_control.matched_wide',return_value=long):
                cap,known,_,support=plan(a,[],k,speed6=True)
                self.assertTrue(known);self.assertGreaterEqual(support,1.50)
                self.assertAlmostEqual(cap,curve_speed(k,speed6=True,observed_corner=True))
                self.assertAlmostEqual(plan(a,[],k,speed6=False)[0],curve_speed(k))
            for wide in (short,None):
                with patch('stage67_camera_control.matched_wide',return_value=wide):
                    self.assertLessEqual(plan(a,[],k,speed6=True)[0],curve_speed(k,speed6=True))

    def test_speed6_guard_only_relaxes_supported_correction(self):
        from unittest.mock import patch
        good=np.vstack((line(.30,.15,1.35),line(-.30,.15,1.35)))
        for points,expected in ((good,1.95),(good[good[:,1]>0],1.40)):
            g=YellowGuard(refine=True,speed6=True)
            # Isolate the correction policy from the exact SAT geometry test.
            with patch.object(g,'distance',side_effect=lambda p,k,h:.07 if k<-.01 else .02):
                v,w,state=g.apply(2.,0.,'TRACKING',points)
            self.assertAlmostEqual(v,expected)
            self.assertEqual(state,'TRACKING')
            self.assertLess(w,0.)
    def test_measured_pace_includes_stops_and_not_commands(self):
        from evaluate_moving_traffic import measured_pace
        t=np.arange(0.,120.01,.1);s=np.minimum(200.,np.maximum(0.,(t-20.)*2.))
        m=measured_pace(t,s)
        self.assertAlmostEqual(m['measured_average_kmh'],6.)
        self.assertAlmostEqual(m['measured_min_rolling_kmh'],0.)
        self.assertAlmostEqual(m['measured_max_rolling_kmh'],7.2)
        self.assertEqual(measured_pace([0,0],[0,1]),{})
    def test_monitor_reuses_server_without_opening_browser_by_default(self):
        import hashlib,subprocess,tempfile,shutil,time
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);testdir=root/'camera/tests';testdir.mkdir(parents=True)
            shutil.copy(Path(__file__).with_name('run_camera_monitor.sh'),testdir)
            bindir=root/'bin';bindir.mkdir()
            fake=bindir/'python'
            fake.write_text('#!/bin/sh\nif [ "$1" = "-" ]; then test -f "$MOCK_READY"; exit $?; fi\n'
                            'echo start >> "$MOCK_STARTS"\ntouch "$MOCK_READY"\nsleep .5\n')
            browser=bindir/'xdg-open'
            browser.write_text('#!/bin/sh\necho opened >> "$MOCK_OPENED"\n')
            for exe in (fake,browser):exe.chmod(0o755)
            ready=root/'ready';starts=root/'starts';opened=root/'opened'
            env=dict(os.environ,PATH=str(bindir)+os.pathsep+os.environ['PATH'],
                     DISPLAY=':mock',MOCK_READY=str(ready),MOCK_STARTS=str(starts),MOCK_OPENED=str(opened))
            env.pop('TT02_MONITOR_OPEN',None)
            tag=hashlib.sha256(str(root).encode()).hexdigest()[:12]
            directory=Path('/dev/shm')/f'tt02-camera-monitor-{os.getuid()}-{tag}'
            try:
                for message in ('Web monitor started:', 'Web monitor already running:'):
                    result=subprocess.run(['bash',str(testdir/'run_camera_monitor.sh'),'ensure'],
                                          env=env,text=True,capture_output=True,check=True,timeout=10)
                    self.assertIn(message+' http://127.0.0.1:8765',result.stderr)
                    self.assertEqual(result.stdout.strip(),str(directory/'frames'))
                time.sleep(.2)
                self.assertEqual(starts.read_text().splitlines(),['start'])
                self.assertFalse(opened.exists())
            finally:shutil.rmtree(directory,ignore_errors=True)

    def test_moving_traffic_lighting_dispatch(self):
        import subprocess,tempfile,shutil
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);testdir=root/'camera/tests';testdir.mkdir(parents=True)
            shutil.copy(Path(__file__).with_name('run_camera_direct.sh'),testdir)
            # Exercise the real dispatcher without starting Gazebo or nested tests.
            (testdir/'run_track100m.sh').write_text('printf "%s|%s|%s|%s|%s\\n" "$TT02_TRAFFIC_COUNT" "$1" "$2" "$3" "$TT02_GUI"\n')
            bindir=root/'bin';bindir.mkdir()
            fake=bindir/'python';fake.write_text('#!/bin/sh\nexit 0\n');fake.chmod(0o755)
            env=dict(os.environ,PATH=str(bindir)+os.pathsep+os.environ['PATH'],
                     TT02_DIRECT_REFINE='12',TT02_VEHICLE_PROFILE='c1',TT02_LIDAR_CONTROL='1',
                     TT02_MONITOR='0',TT02_GUI='1',TT02_GAZEBO_GUI='0')
            for count in (3,10):
                for light in ('normal','bright','dark','mixed'):
                    proc=subprocess.run(['bash',str(testdir/'run_camera_direct.sh'),f'traffic-moving-{count}',light],
                        env=env,text=True,capture_output=True,check=True)
                    self.assertEqual(proc.stdout.strip(),f'{count}|{light}|two-laps|fast|0')
            (testdir/'run_track100m.sh').write_text('printf "%s|%s|%s|%s\n" "$TT02_TRAFFIC_COUNT" "$TT02_SPEED6" "$TT02_REQUIRED_LAPS" "$TT02_TRAFFIC_SECONDS"\n')
            proc=subprocess.run(['bash',str(testdir/'run_camera_direct.sh'),'traffic-moving-10-pace','normal'],
                env=env,text=True,capture_output=True,check=True)
            self.assertEqual(proc.stdout.strip(),'10|1|10|1200')
            proc=subprocess.run(['bash',str(testdir/'run_camera_direct.sh'),'traffic-moving-3','invalid'],
                env=env,text=True,capture_output=True)
            self.assertEqual(proc.returncode,2)
    def test_fleet_local_pass_events_reject_false_crossings(self):
        from evaluate_moving_traffic import fleet_forward_pass_events
        d=np.array([101.,100.4,100.,99.6,99.])
        x=np.array([1.,.4,0.,-.4,-1.])
        y=np.full(5,.45);h=np.zeros(5);t=np.arange(5)*.1
        def count(d,x,y,t=t):return fleet_forward_pass_events(d,x,y,h,t,100.)[0]
        self.assertEqual(count(d,x,y),1)  # physical pass at road-station seam
        self.assertEqual(count(d[::-1],x[::-1],y),0)  # rear -> ahead is not ego pass
        self.assertEqual(count(d,x,np.zeros(5)),0)  # no side-by-side geometry
        self.assertEqual(count(np.array([48.,49.,50.,51.,52.]),x,y),0)  # distant wrap
        self.assertEqual(count(d,x,y,np.array([0.,.1,.5,.6,.7])),0)  # data gap
        self.assertEqual(fleet_forward_pass_events(d,x,y,h,np.zeros(5),100.)[0],0)

    def test_fleet_performance_keeps_endurance_and_pace_independent(self):
        from evaluate_moving_traffic import fleet_performance_metrics
        results=[dict(target_name='traffic_1',aligned_pose_coverage=True,
                      measured_average_kmh=4.65,measured_elapsed_sim_s=773.68)]
        run=dict(input_fps_status='FAIL',fps_status='FAIL',input_fps_wall=59.55,
                 output_fps_wall=49.53,return_progress_source='DISABLED_MULTI_TARGET')
        result=fleet_performance_metrics(results,run,True,10)
        self.assertEqual(result['endurance_status'],'PASS')
        self.assertEqual(result['pace_status'],'FAIL')
        self.assertEqual(result['performance_goal_status'],'FAIL')
        self.assertAlmostEqual(result['measured_average_lap_s'],77.368)
        results[0]['measured_average_kmh']=6.1;run.update(input_fps_status='PASS',fps_status='PASS')
        self.assertEqual(fleet_performance_metrics(results,run,True,10)['performance_goal_status'],'PASS')
        results[0]['aligned_pose_coverage']=False
        self.assertEqual(fleet_performance_metrics(results,run,True,10)['performance_goal_status'],'UNVERIFIED')

    def test_receiver_sequence_span(self):
        r=input_metrics((1,1000000000,1000000000),(61,2000000000,2000000000))
        self.assertEqual(r['input_fps_wall'],60.);self.assertEqual(r['input_fps_status'],'PASS')
        r=input_metrics((1,1000000000,1000000000),(61,2200000000,2000000000))
        self.assertEqual(r['input_fps_wall'],50.);self.assertEqual(r['input_fps_sim'],60.)
        self.assertEqual(r['input_fps_status'],'FAIL')
        self.assertEqual(input_metrics(None,None)['input_fps_status'],'FAIL')

if __name__=='__main__':unittest.main()
