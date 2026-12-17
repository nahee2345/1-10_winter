"""Live camera-only drive trial with timestamp and command evidence."""
import argparse,ctypes as C,csv,json,sys,time,os,faulthandler
faulthandler.enable()
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import cv2,numpy as np
from functools import partial
from lens_pipeline import Lens
from ground_bev import GroundBEV
from cuda_projection import CudaProjection
from cuda_stream_pool import memory_sample
from cuda_segmentation import CudaDetector
from cuda_components import CudaComponents
from cuda_topology import CudaThinner
from native_tracker import NativeTracker
from scale_pipeline import ScaleProcessor,analyse_scale
from directional_tracker import overlay
from moving_camera_control import CameraController,MAX_SPEED
from accuracy_camera_control import AccuracyController,STRAIGHT_SPEED
from stage66_camera_control import Stage66Controller
from stage67_camera_control import Stage67Controller
from stage68_camera_control import Stage68Controller
from stage70_camera_control import Stage70Controller
from stage71_camera_control import Stage71Controller
ROOT=Path(__file__).resolve().parents[1]
def run(root,seconds,speed=.30,accuracy=False,stage66=False,baseline=False,stage67=False,stage68=False,stage69=False,stage70=False,stage71=False):
    if sum((accuracy,stage66,baseline,stage67,stage68,stage69,stage70,stage71))>1:raise ValueError('conflicting profiles')
    if accuracy and speed>STRAIGHT_SPEED+1e-9:raise ValueError('accuracy profile max 6 km/h')
    if not 0<speed<=(11./3.6 if stage69 or stage70 or stage71 else MAX_SPEED):raise ValueError('invalid target speed')
    meta=json.loads((root/'mount.json').read_text())
    if meta['mode']!='MOVING_EXPERIMENTAL':raise ValueError('not moving test world')
    if speed>float(meta.get('drive_speed_limit_mps',1.))+1e-9:
        raise ValueError('requested speed exceeds compiled drive limit; rebuild matching test world')
    cv2.setNumThreads(1)
    lens=Lens('nominal',str(ROOT/'config/calibration_nominal_synthetic.json'))
    extent=tuple(meta['self_exclusion_m'])
    near=GroundBEV(lens.K,lens.size,.30,39.,1.,.8,.0025,self_exclusion=extent)
    wide=GroundBEV(lens.K,lens.size,.30,39.,3.5 if stage69 or stage70 or stage71 else 3.,1.5,.005,self_exclusion=extent)
    print('STARTUP_CUDA_INITIALIZING',flush=True)
    proj=CudaProjection();det=CudaDetector(proj.cp,rolling=True)
    comp=CudaComponents(proj.cp,batched=True,paired=True,joint=True,rank_only=True)
    fast_path=os.environ.get('TT02_CONTROL_ONLY')=='1'
    if fast_path:
        if not stage71:raise ValueError('control-only mode requires Stage71')
        from control_scale import analyse_control_scale
        worker=partial(analyse_control_scale,detector=det,tracker=NativeTracker(compact=True),finisher=comp.finish)
    else:
        worker=partial(analyse_scale,thinner=CudaThinner(proj.cp,paired=True,cropped=True),
                       detector=det,tracker=NativeTracker(compact=True),finisher=comp.finish)
    # Avoid first-frame OpenCV color conversion initialization in timing.
    if fast_path:cv2.cvtColor(np.zeros((8,8,3),np.uint8),cv2.COLOR_BGR2LAB)
    direct_refine=int(os.environ.get('TT02_DIRECT_REFINE','0'))
    if direct_refine not in (0,1,2,3,4,5,6,7,8,9,10,11,12):raise ValueError('invalid direct refinement')
    pace=os.environ.get('TT02_SPEED6','0')
    if pace not in ('0','1'):raise ValueError('TT02_SPEED6 must be 0 or 1')
    speed6=pace=='1'
    front_side_flag=os.environ.get('TT02_FRONT_SIDE_GUARD','0')
    if front_side_flag not in ('0','1'):raise ValueError('TT02_FRONT_SIDE_GUARD must be 0 or 1')
    front_side_guard=front_side_flag=='1'
    if front_side_guard and not (stage71 and direct_refine==12 and os.environ.get('TT02_TRACK100M')=='1' and os.environ.get('TT02_LIDAR_CONTROL')=='1' and os.environ.get('TT02_BOUNDARY_CONTROL')=='1' and os.environ.get('TT02_EXPERIMENTAL_OVERTAKE')=='1' and os.environ.get('TT02_TRAFFIC_COUNT') in ('2','3')):
        raise ValueError('front side guard requires Stage71 R12 C1 multi-target Gazebo trial')
    if speed6 and not (stage71 and direct_refine==12 and os.environ.get('TT02_TRACK100M')=='1' and os.environ.get('TT02_LIDAR_CONTROL')=='1' and os.environ.get('TT02_BOUNDARY_CONTROL')=='1'):
        raise ValueError('speed6 requires Stage71 R12 100m with active C1 and yellow guard')
    print('STARTUP_CUDA_READY',flush=True)
    proc=ScaleProcessor(True);controller=Stage71Controller(refine=direct_refine,speed6=speed6) if stage71 else Stage70Controller() if stage70 else Stage68Controller(fast=stage69) if stage68 or stage69 else (Stage67Controller() if stage67 else (Stage66Controller(baseline=baseline) if stage66 or baseline else (AccuracyController() if accuracy else CameraController())))
    lib=C.CDLL(str(root/'live_bridge.so'))
    lib.bridge_open.argtypes=[C.c_char_p,C.c_char_p];lib.bridge_open.restype=C.c_void_p
    lib.bridge_read.argtypes=[C.c_void_p,C.c_void_p,C.POINTER(C.c_int64),C.c_int64]
    lib.bridge_command.argtypes=[C.c_void_p,C.c_double,C.c_double,C.c_int64,C.c_int64]
    lib.bridge_close.argtypes=[C.c_void_p];lib.bridge_close.restype=None
    handle=lib.bridge_open(str(root/'poses.csv').encode(),meta['world'].encode())
    if not handle:raise RuntimeError('transport setup failed')
    lidar_enabled=bool(meta.get('lidar_enabled',False));lidar_stats=None
    if lidar_enabled:
        lib.bridge_enable_lidar.argtypes=[C.c_void_p];lib.bridge_enable_lidar.restype=C.c_int
        lib.bridge_lidar_stats.argtypes=[C.c_void_p,C.POINTER(C.c_int64)];lib.bridge_lidar_stats.restype=None
        if not lib.bridge_enable_lidar(handle):
            lib.bridge_close(handle);proc.close();raise RuntimeError('native lidar subscription failed')
        lidar_stats=(C.c_int64*6)()
    lidar_guard=None;lidar_last_diagnostic=None;overtake_trial=None;last_maneuver_log=None;last_maneuver_stamp=None
    lidar_control=os.environ.get('TT02_LIDAR_CONTROL','0')=='1'
    if lidar_control:
        if not lidar_enabled or direct_refine not in (11,12) or not stage71:
            lib.bridge_close(handle);proc.close();raise ValueError('lidar control requires C1 R11/R12 Stage71')
        from c1_follow_guard import C1FollowGuard,PaceEligibility,ScanRecoveryGate
        lidar_guard=C1FollowGuard();pace_gate=PaceEligibility() if speed6 else None;scan_gate=ScanRecoveryGate()
        if os.environ.get('TT02_EXPERIMENTAL_OVERTAKE')=='1':
            fixture=json.loads((root/'traffic_fixture.json').read_text())
            if os.environ.get('TT02_TRAFFIC_MOVING')!='1' or fixture.get('target_count') not in (1,2,3) or fixture.get('target_static') is not False:
                raise ValueError('experimental overtake requires one to three scripted moving Gazebo targets')
            from single_target_overtake_trial import SingleTargetOvertakeTrial
            overtake_trial=SingleTargetOvertakeTrial(target_count=fixture['target_count'],front_side_guard=front_side_guard)
        lib.bridge_read_lidar.argtypes=[C.c_void_p,C.POINTER(C.c_double),C.POINTER(C.c_double),C.POINTER(C.c_int64),C.c_int64]
        lib.bridge_read_lidar.restype=C.c_int
        scan_ranges=(C.c_double*500)();scan_angles=(C.c_double*2)();scan_info=(C.c_int64*3)()
    from camera_monitor_io import CameraPublisher
    observer=CameraPublisher();observer_opened=observer.enabled
    print('STARTUP_WEB_PUBLISHER', 'READY' if observer_opened else 'NOT_CONNECTED',flush=True)
    # Web rendering is independent from the camera/actuator cadence.
    publish_hz=float(os.environ.get('TT02_MONITOR_PUBLISH_FPS','30'))
    if not 1<=publish_hz<=60:raise ValueError('monitor publish FPS must be 1 through 60')
    observer.min_publish_interval=1./publish_hz
    monitor=None;recovery_frames=0;last_anchor=None;branch_control=None;yellow_guard=None
    boundary_mode=os.environ.get('TT02_BOUNDARY_CONTROL')=='1'
    if boundary_mode:
        if os.environ.get('TT02_VARIABLE_BRANCH')!='1':raise ValueError('yellow guard requires variable branch mode')
        from yellow_envelope_control import YellowGuard,observed_points,visible_near_boundary,additional_wide_yellow_points
        yellow_guard=YellowGuard(refine=bool(direct_refine),speed6=speed6)
    if os.environ.get('TT02_VARIABLE_BRANCH')=='1':
        if not stage71 or meta.get('track',{}).get('model')!='track_variable_100m':raise ValueError('branch mode requires variable track Stage71')
        from variable_branch_control import BranchControl
        branch_control=BranchControl(controller,enhanced=boundary_mode,merge_fast=direct_refine in (4,5,6,7,8,9,10,11,12),reseed=direct_refine in (5,6,7,8,9,10,11,12),common_prefix=direct_refine in (6,7,8,9,10,11,12),near_only=direct_refine in (7,8,9,10,11,12),raw_merge=direct_refine in (8,9,10,11,12))
    if os.environ.get('TT02_TWO_LAP_TRIAL')=='1':
        if not stage71 or meta.get('track',{}).get('name')!='track_3lane_100m':raise ValueError('two-lap supervisor requires 100m Stage71')
        sys.path.insert(0,str(Path(__file__).resolve().parent))
        from track100m_trial import TrialMonitor,recover_current_wide,PoseRecoveryGate
        monitor=TrialMonitor(root);pose_gate=PoseRecoveryGate();lib.bridge_trial_pose.argtypes=[C.c_void_p,C.POINTER(C.c_double),C.POINTER(C.c_int64)];lib.bridge_trial_pose.restype=C.c_int
        pose=(C.c_double*3)();pose_times=(C.c_int64*2)()
    rgb=np.empty((1200,1920,3),np.uint8);info=(C.c_int64*4)()
    last=0;start_stamp=None;started=time.monotonic();last_frame=started;count=0;good=0;loss=0
    end='WALL_TIMEOUT';last_wide=None;log=root/'perception.csv';error=None
    pose_wait_since=None;pose_wait_events=0;pose_recovered=0;pose_wait_max_s=0.
    last_loss_snapshot={};last_pose_watchdog=None
    output_start=None;output_end=None;accepted=0;moving_outputs=0;first_output_stamp=None;last_output_stamp=None
    rx_first=rx_last=None
    last_lidar_age_ms=None
    first_camera=None;first_command=None;first_motion=None;motion_warned=False
    traffic_scan_log=(root/'traffic_scan_points.jsonl').open('w') if (root/'traffic_fixture.json').is_file() else None
    try:
        with log.open('w') as f,(root/'gpu_memory.csv').open('w') as mf:
            mem=csv.writer(mf);mem.writerow(['sequence','stamp_ns','device_free_bytes','device_total_bytes','pool_used_bytes','pool_total_bytes','released_bytes'])
            writer=csv.writer(f);writer.writerow(['sequence','stamp_ns','age_ms','near_paths','wide_paths','processing_ms','speed','yaw_rate','state','invalid_received','anchor_y_m','recovery_frames','command_curvature','control_mode','fit_offset_m','fit_heading_rad','steer_command_rad','preview_m','speed_limit_mps','lookahead_m','straight_stable_s','fast_stable_s','mode_reason','straight_hold_s','base_curvature','straight_blend','curve_distance_m','yellow_predicted_clearance_m','yellow_guard_reason','yellow_guard_ms','receiver_arrival_estimate_ns','straight_error_cap_mps','straight_predicted_offset_m','branch_reason','merge_reseed_reason','pre_yellow_speed_mps','pre_lidar_speed_mps','lidar_reason','lidar_gap_m','lidar_cap_mps','lidar_age_ms','overtake_phase','overtake_reason','return_front_proxy_m','pace_gate_reason','pace_eligible'])
            while time.monotonic()-started<(450 if accuracy or stage66 or baseline or stage67 or stage68 or stage69 or stage70 or stage71 else 120):
                if count==0 and time.monotonic()-started>=15.:
                    end='STARTUP_CAMERA_OR_POSE_TIMEOUT';print(end,'first_camera',first_camera,flush=True);break
                if monitor is not None:
                    ready=lib.bridge_trial_pose(handle,pose,pose_times)
                    gate_status=pose_gate.update(time.monotonic(),bool(ready),pose_times[1],pose_times[0]) if count else ('READY' if ready and 0<=pose_times[1]<=150_000_000 else 'WAIT')
                    if gate_status in ('READY','RECOVERED'):
                        if pose_wait_since is not None:
                            waited=time.monotonic()-pose_wait_since
                            pose_wait_max_s=max(pose_wait_max_s,waited);pose_recovered+=1
                            print('SUPERVISOR_POSE_RECOVERED',round(waited,3),flush=True)
                            pose_wait_since=None;last_frame=time.monotonic()
                        stop=monitor.update(*pose,pose_times[0])
                        if first_command is not None and first_motion is None and monitor.progress-first_command['progress_m']>=.10:
                            first_motion=dict(stamp_ns=int(pose_times[0]),forward_progress_m=monitor.progress-first_command['progress_m'])
                            print('STARTUP_MOTION_VERIFIED',first_motion,flush=True)
                        if stop:
                            end=stop;lib.bridge_command(handle,0.,0.,0,0)
                            if count and stop=='YELLOW_BOUNDARY_ENVELOPE':
                                cv2.imwrite(str(root/'boundary_camera.jpg'),im)
                                cv2.imwrite(str(root/'boundary_near.png'),overlay(scales[0]['im'],paths,near.resolution))
                                cv2.imwrite(str(root/'boundary_wide.png'),overlay(scales[1]['im'],scales[1]['paths']['paths'],wide.resolution))
                                cv2.imwrite(str(root/'boundary_yellow_near.png'),scales[0]['result']['yellow'])
                                cv2.imwrite(str(root/'boundary_yellow_wide.png'),scales[1]['result']['yellow'])
                                (root/'boundary_paths.json').write_text(json.dumps(dict(near=paths,wide=scales[1]['paths']['paths'],pose=list(pose),stamp=stamp,yellow_guard_reason=yellow_guard.reason if yellow_guard is not None else None,yellow_predicted_clearance_m=yellow_guard.clearance if yellow_guard is not None else None,overtake_phase=getattr(overtake_trial,'phase',None),overtake_reason=getattr(overtake_trial,'reason',None),overtake_fit=getattr(overtake_trial,'last_fit',None),overtake_path=getattr(overtake_trial,'path',None).tolist() if getattr(overtake_trial,'path',None) is not None else None),indent=2))
                            break
                    else:
                        lib.bridge_command(handle,0.,0.,0,0)
                        # A stale supervisor sample never authorizes motion.
                        # A bounded stopped recovery is allowed; a persistent
                        # outage still terminates as a failed trial.
                        if count:
                            now=time.monotonic()
                            if pose_wait_since is None:
                                pose_wait_since=now;pose_wait_events+=1
                                controller.speed=0.
                                if speed6:pace_gate.reset_observation();controller.speed6=False;yellow_guard.speed6=False
                                if branch_control is not None:branch_control.v=0.;branch_control.stamp=None
                                if overtake_trial is not None:
                                    overtake_trial.pause_for_sensor_loss()
                                last_pose_watchdog=dict(frame=count,ready=bool(ready),pose_age_ms=float(pose_times[1])/1e6,last_stamp_ns=monitor.last_stamp,last_camera_stamp_ns=rx_last[2] if rx_last is not None else None,last_lidar_age_ms=last_lidar_age_ms,wall_ns=time.monotonic_ns())
                                (root/'supervisor_watchdog.json').write_text(json.dumps(last_pose_watchdog,indent=2))
                                print('SUPERVISOR_POSE_WAIT',last_pose_watchdog,flush=True)
                            waited=now-pose_wait_since
                            pose_wait_max_s=max(pose_wait_max_s,waited)
                            if gate_status=='TIMEOUT' or waited>=2.:end='SUPERVISOR_POSE_TIMEOUT';break
                        time.sleep(.005);continue
                if not lib.bridge_read(handle,rgb.ctypes.data,info,last):
                    if time.monotonic()-last_frame>.25:
                        lib.bridge_command(handle,0.,0.,0,0)
                        if count and time.monotonic()-last_frame>2:end='IMAGE_TIMEOUT';break
                    time.sleep(.002);continue
                received=time.monotonic_ns();seq,stamp,age,bad=info;last=seq;last_frame=time.monotonic()
                prior_rx=rx_last
                rx_last=(int(seq),int(received-age),int(stamp))
                initial_camera_age_ms=float(age)/1e6
                if first_camera is None:
                    first_camera=dict(sequence=int(seq),stamp_ns=int(stamp),age_ms=initial_camera_age_ms)
                    print('STARTUP_FIRST_CAMERA',first_camera,flush=True)
                if rx_first is None:rx_first=rx_last
                if start_stamp is None:start_stamp=stamp
                if (stamp-start_stamp)/1e9>=seconds:end='TIME_LIMIT';break
                if age>150_000_000:
                    lib.bridge_command(handle,0.,0.,seq,age);controller.speed=0.
                    if branch_control is not None:branch_control.v=0.;branch_control.stamp=None
                    if front_side_guard and overtake_trial is not None:overtake_trial.pause_for_sensor_loss()
                    continue
                if output_start is None:output_start=time.monotonic_ns();first_output_stamp=stamp
                im=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
                do_wide=accuracy or stage66 or stage67 or stage68 or stage69 or stage70 or stage71 or speed>8./3.6+1e-9 or count%2==0
                t=time.perf_counter()
                scales,_,_,_=proc.run_projected(proj.frame,im,lens,lens.rect_valid,near,wide if do_wide else None,False,det,'bright',worker)
                paths=scales[0]['paths']['paths']
                if do_wide:last_wide=scales[1]
                wp=scales[1]['paths']['paths'] if do_wide else []
                lidar_age_ms=None
                if lidar_guard is not None:
                    lidar_read_wall=time.monotonic()
                    got=lib.bridge_read_lidar(handle,scan_ranges,scan_angles,scan_info,lidar_guard.seq)
                    if got<0:
                        # Last native message invalid: cannot reuse the older scan.
                        lidar_guard.valid=False;lidar_guard.scan_reason='NATIVE_INVALID_OR_WAIT'
                        age_s=float('inf');delta_s=float('inf')
                    else:
                        if got==1:
                            lidar_guard.ingest(int(scan_info[0]),int(scan_info[1]),scan_angles,scan_ranges)
                            if traffic_scan_log is not None:
                                traffic_scan_log.write(json.dumps(dict(stamp_ns=int(scan_info[1]),valid=lidar_guard.valid,points_m=lidar_guard.points.tolist()),allow_nan=False)+'\n')
                        age_s=scan_info[2]/1e9;delta_s=(stamp-scan_info[1])/1e9
                        lidar_age_ms=age_s*1000
                if speed6:
                    eligible=pace_gate.update(int(stamp),lidar_guard,age_s,delta_s,
                        overtake_trial.phase if overtake_trial is not None else 'FOLLOW',paths,wp,previous_speed=controller.speed)
                    controller.speed6=eligible
                    yellow_guard.speed6=eligible
                guard_ms=0.;pre_yellow_speed=None;previous_speed=controller.speed
                if branch_control is not None:
                    guard_start=time.perf_counter()
                    yellow=observed_points(scales,near.resolution,wide.resolution) if yellow_guard is not None else None
                    near_observation=(scales[0]['result']['center'],scales[0]['valid'],near.resolution) if direct_refine in (4,5,6,7,8,9,10,11,12) else None
                    raw_observations=tuple((q['result']['center_raw'],q['valid'],res) for q,res in zip(scales,(near.resolution,wide.resolution))) if direct_refine in (8,9,10,11,12) and do_wide else None
                    v,w,state=branch_control.update(paths,speed,wp,stamp,boundary_visible=yellow is not None and visible_near_boundary(yellow),near_observation=near_observation,raw_observations=raw_observations)
                    pre_yellow_speed=v
                    if yellow_guard is not None:
                        v,w,state=yellow_guard.apply(v,w,state,yellow)
                        branch_control.v=v;controller.speed=v
                        if v>0:branch_control.previous_k=w/v;controller.delta=float(np.arctan(.257*w/v))
                        if yellow_guard.reason!='YELLOW_CLEAR':controller.mode_reason=yellow_guard.reason
                    if yellow_guard is not None:guard_ms=(time.perf_counter()-guard_start)*1000
                else:v,w,state=controller.update(paths,speed,wp,stamp)
                if branch_control is not None:
                    if state=='RECOVERING_WIDE':recovery_frames+=1
                elif monitor is not None:
                    if state=='TRACKING':last_anchor=controller.anchor
                    elif state=='CENTRAL_PATH_UNCERTAIN':
                        recovered=recover_current_wide(scales[1]['paths']['paths'],last_anchor,speed)
                        if recovered is not None:
                            v,w=recovered;state='RECOVERING_WIDE';recovery_frames+=1
                    # If no current confirmed path, keep zero command and observe.
                pre_lidar_speed=v
                camera_state=state
                pending_lidar_diagnostic=False
                if lidar_guard is not None:
                    # Recheck wall freshness after camera planning; moving the
                    # scan read earlier must never weaken the final stale gate.
                    scan_age_elapsed=max(0.,time.monotonic()-lidar_read_wall)
                    age_s+=scan_age_elapsed
                    lidar_age_ms=age_s*1000 if np.isfinite(age_s) else None
                    if state=='RECOVERING_WIDE' and v>0 and controller.follow_points is None and getattr(controller,'monitor_wide',None) is not None:
                        # Current camera recovery path, in rear-axle coordinates.
                        controller.follow_points=np.asarray(controller.monitor_wide,float)+[.1285,0.]
                    previously_paused=scan_gate.paused
                    scan_status=scan_gate.update(time.monotonic(),lidar_guard,age_s,delta_s)
                    if scan_status in ('LOST','WAIT'):
                        if overtake_trial is not None and overtake_trial.phase not in ('FOLLOW','MERGE_FOLLOW'):
                            overtake_trial.pause_for_sensor_loss()
                        elif front_side_guard and overtake_trial is not None and not previously_paused:
                            overtake_trial.note_side_sensor_loss(stamp)
                        if overtake_trial is not None:
                            controller.trial_overtake_path=None
                            controller.trial_overtake_reason='SCAN_RECOVERY_WAIT'
                        v=w=0.;state='LIDAR_RECOVERY_WAIT'
                    elif overtake_trial is not None:
                        v,w,state=overtake_trial.update(v,w,state,stamp=stamp,wide=wp,
                            follow=controller.follow_points,yellow=yellow,guard=lidar_guard,
                            age=age_s,delta=delta_s,previous_speed=previous_speed,near=paths,
                            wide_yellow_support=(lambda:additional_wide_yellow_points(scales,wide.resolution)) if front_side_guard and do_wide else None)
                        if overtake_trial.recovery_follow is not None:
                            controller.follow_points=overtake_trial.recovery_follow
                        controller.trial_overtake_path=overtake_trial.path
                        controller.trial_overtake_reason=overtake_trial.reason
                        if overtake_trial.phase!='FOLLOW':
                            controller.mode_reason=overtake_trial.reason
                            if v>0 and overtake_trial.path is not None:
                                controller.follow_points=overtake_trial.path[8:]
                                v,w,state=yellow_guard.apply(v,w,state,yellow)
                                # A guard adjustment is not a validated lane-change path.
                                if yellow_guard.reason!='YELLOW_CLEAR':
                                    v=w=0.;state='OVERTAKE_WAIT'
                                    overtake_trial.reason='WAIT_'+yellow_guard.reason
                                    controller.trial_overtake_reason=overtake_trial.reason
                    # Include time spent generating and validating the maneuver.
                    # Never send a command using a scan that expired meanwhile.
                    age_s+=max(0.,time.monotonic()-lidar_read_wall)-max(0.,scan_age_elapsed)
                    lidar_age_ms=age_s*1000 if np.isfinite(age_s) else None
                    v,w,state=lidar_guard.apply(v,w,state,age_s,delta_s,controller.follow_points,previous_speed)
                    last_lidar_age_ms=lidar_age_ms
                    if state=='LIDAR_UNAVAILABLE':
                        previously_paused=scan_gate.paused
                        scan_gate.update(time.monotonic(),lidar_guard,age_s,delta_s)
                        if overtake_trial is not None and overtake_trial.phase not in ('FOLLOW','MERGE_FOLLOW'):
                            overtake_trial.pause_for_sensor_loss()
                            controller.trial_overtake_path=None
                            controller.trial_overtake_reason='SCAN_RECOVERY_WAIT'
                        elif front_side_guard and overtake_trial is not None and not previously_paused:
                            overtake_trial.note_side_sensor_loss(stamp)
                    controller.speed=v
                    if branch_control is not None:
                        branch_control.v=v
                        if v>0:
                            # Preserve actual final steering for branch continuity on handoff.
                            branch_control.previous_k=w/v;controller.delta=float(np.arctan(.257*w/v))
                    diagnostic_key=(lidar_guard.reason,lidar_guard.scan_reason)
                    pending_lidar_diagnostic=diagnostic_key!=lidar_last_diagnostic and lidar_guard.reason in ('LIDAR_STALE_OR_INVALID','LIDAR_OBSERVED_STOP','LIDAR_OBSERVED_SLOW')
                    lidar_last_diagnostic=diagnostic_key
                elapsed=(time.perf_counter()-t)*1000
                age+=time.monotonic_ns()-received
                if age>150_000_000:v=w=0.;state='STALE_FRAME';controller.speed=0.
                if state=='STALE_FRAME' and branch_control is not None:branch_control.v=0.;branch_control.stamp=None
                command_ok=lib.bridge_command(handle,v,w,seq,age)
                if not command_ok:v=w=0.;state='COMMAND_REJECTED';controller.speed=0.
                if not command_ok and branch_control is not None:branch_control.v=0.;branch_control.stamp=None
                if front_side_guard and overtake_trial is not None and state in ('STALE_FRAME','COMMAND_REJECTED'):
                    overtake_trial.pause_for_sensor_loss()
                # Serialize diagnostic data only AFTER issuing the guarded
                # actuator command, particularly an emergency zero command.
                if pending_lidar_diagnostic:
                    timing=dict(camera_stamp_ns=int(stamp),scan_age_s=age_s if np.isfinite(age_s) else None,
                                scan_delta_s=delta_s if np.isfinite(delta_s) else None,pre_lidar_speed_mps=pre_lidar_speed,
                                scan_sequence=int(lidar_guard.seq),camera_rx_age_ms=initial_camera_age_ms,
                                frame_command_age_ms=float(age)/1e6,processing_ms=float(elapsed),
                                receive_interval_ms=(rx_last[1]-prior_rx[1])/1e6 if prior_rx is not None else None,
                                sim_interval_ms=(rx_last[2]-prior_rx[2])/1e6 if prior_rx is not None else None,
                                pose_age_at_loop_start_ms=float(pose_times[1])/1e6 if monitor is not None else None,
                                pose_stamp_ns_at_loop_start=int(pose_times[0]) if monitor is not None else None,
                                native_lidar_read_code=int(got),scan_reason=lidar_guard.scan_reason,
                                command_accepted=bool(command_ok),final_state=state,reason=lidar_guard.reason,wall_ns=time.monotonic_ns())
                    record=lidar_guard.diagnostic();record.update(timing)
                    (root/'lidar_last_intervention.json').write_text(json.dumps(record,indent=2,allow_nan=False))
                    if lidar_guard.reason=='LIDAR_STALE_OR_INVALID':
                        with (root/'sensor_timing_events.jsonl').open('a') as timing_log:
                            timing_log.write(json.dumps(timing,allow_nan=False)+'\n')
                if overtake_trial is not None:
                    dt_confirm=(stamp-last_maneuver_stamp)/1e9 if last_maneuver_stamp is not None else 0.
                    last_maneuver_stamp=stamp
                    overtake_trial.confirm_command(command_ok and 0<dt_confirm<=.15,v,state,dt_confirm)
                    controller.trial_overtake_reason=overtake_trial.reason
                if command_ok:
                    accepted+=1
                    if v>0 and state in ('TRACKING','RECOVERING_WIDE'):
                        moving_outputs+=1
                        if first_command is None:
                            first_command=dict(sequence=int(seq),stamp_ns=int(stamp),speed_mps=float(v),state=state,progress_m=monitor.progress if monitor is not None else None)
                            print('STARTUP_FIRST_MOVING_COMMAND',first_command,flush=True)
                if not motion_warned and time.monotonic()-started>=15. and (first_command is None or (monitor is not None and first_motion is None)):
                    motion_warned=True
                    print('STARTUP_NO_MOTION_YET',dict(state=state,camera_state=camera_state,lidar_reason=getattr(lidar_guard,'reason',None),yellow_reason=getattr(yellow_guard,'reason',None),command_accepted=bool(command_ok),speed_mps=float(v),frame_age_ms=float(age)/1e6),flush=True)
                if observer.enabled:
                    observer.publish(seq,stamp,im,scales,controller,v,w,state,elapsed,age,command_ok,yellow_guard,branch_control,bad,camera_state=camera_state,camera_speed=pre_lidar_speed,lidar_reason=getattr(lidar_guard,'reason',None),lidar_guard=lidar_guard,lidar_age_ms=lidar_age_ms)
                last_output_stamp=stamp
                if state in ('TRACKING','RECOVERING_WIDE'):good+=1;loss=0
                else:loss+=1
                writer.writerow([seq,stamp,age/1e6,len(paths),len(last_wide['paths']['paths']) if do_wide else '',elapsed,v,w,state,bad,controller.anchor,controller.recovery,w/v if v else 0.,getattr(controller,'mode',''),getattr(controller,'offset',None),getattr(controller,'heading',None),float(np.arctan(.257*w/v)) if v else 0.,getattr(controller,'preview_m',None),getattr(controller,'speed_limit_mps',None),getattr(controller,'lookahead_m',None),getattr(controller,'stable_time',None),getattr(controller,'fast_stable_time',None),getattr(controller,'mode_reason',None),getattr(controller,'hold_s',None),getattr(controller,'raw_k',None),getattr(controller,'blend',None),getattr(controller,'curve_distance_m',None),yellow_guard.clearance if yellow_guard is not None else None,yellow_guard.reason if yellow_guard is not None else None,guard_ms,rx_last[1],getattr(controller,'error_cap_mps',None),getattr(controller,'predicted_offset_m',None),getattr(branch_control,'reason',None),getattr(branch_control,'reseed_reason',None),pre_yellow_speed,pre_lidar_speed,lidar_guard.reason if lidar_guard is not None else None,lidar_guard.gap if lidar_guard is not None else None,lidar_guard.cap if lidar_guard is not None else None,lidar_age_ms,getattr(overtake_trial,'phase',None),getattr(overtake_trial,'reason',None),getattr(overtake_trial,'front_proxy',None),pace_gate.reason if speed6 else None,bool(controller.speed6) if speed6 else False])
                count+=1
                if overtake_trial is not None:
                    key=(overtake_trial.phase,overtake_trial.reason,state)
                    if key!=last_maneuver_log:
                        print('maneuver_event',count,*key,'speed',v,'fit',overtake_trial.last_fit,'yellow_arc_clearance',overtake_trial.guard_clearance,flush=True)
                        last_maneuver_log=key
                if count%(120 if fast_path else 30)==1:
                    mem.writerow([seq,stamp,*memory_sample(proj.cp,trim=True)]);mf.flush()
                    cv2.imwrite(str(root/'latest_camera.jpg'),im)
                    cv2.imwrite(str(root/'latest_near.png'),overlay(scales[0]['im'],paths,near.resolution))
                    if last_wide is not None:cv2.imwrite(str(root/'latest_wide.png'),overlay(last_wide['im'],last_wide['paths']['paths'],wide.resolution))
                    f.flush();print('frame',count,'state',state,'speed',v,'paths',len(paths),
                                    'lidar',lidar_guard.reason if lidar_guard is not None else 'monitor',
                                    'scan',lidar_guard.scan_reason if lidar_guard is not None else '',
                                    'masked',lidar_guard.masked_count if lidar_guard is not None else 0,
                                    'bad',lidar_guard.bad_count if lidar_guard is not None else 0,
                                    'maneuver',getattr(overtake_trial,'phase','-'),
                                    'reason',getattr(overtake_trial,'reason','-'),
                                    'return_proxy',getattr(overtake_trial,'front_proxy',None),flush=True)
                if loss in (1,15) and time.monotonic()-last_loss_snapshot.get(loss,-1e9)>=2.:
                    last_loss_snapshot[loss]=time.monotonic()
                    cv2.imwrite(str(root/f'loss_{loss}_camera.jpg'),im)
                    cv2.imwrite(str(root/f'loss_{loss}_near.png'),overlay(scales[0]['im'],paths,near.resolution))
                    if direct_refine in (8,9,10,11,12):
                        for name,q in zip(('near','wide'),scales):
                            cv2.imwrite(str(root/f'loss_{loss}_{name}_raw.png'),q['result']['center_raw'])
                            cv2.imwrite(str(root/f'loss_{loss}_{name}_filtered.png'),q['result']['center'])
                            cv2.imwrite(str(root/f'loss_{loss}_{name}_valid.png'),q['valid'])
                    if last_wide is not None:cv2.imwrite(str(root/f'loss_{loss}_wide.png'),overlay(last_wide['im'],last_wide['paths']['paths'],wide.resolution))
                    (root/f'loss_{loss}_paths.json').write_text(json.dumps(dict(sequence=seq,stamp_ns=stamp,state=state,anchor=controller.anchor,near=paths,wide=last_wide['paths']['paths'] if do_wide else []),indent=2))
                if loss>=15 and monitor is None:end='PERCEPTION_LOSS';break
    except Exception as exc:
        error=f'{type(exc).__name__}: {exc}'
        oom=isinstance(exc,proj.cp.cuda.memory.OutOfMemoryError) or (isinstance(exc,proj.cp.cuda.runtime.CUDARuntimeError) and getattr(exc,'status',None)==2)
        end='GPU_OOM' if oom else 'CONTROLLER_ERROR'
        print(error,file=sys.stderr,flush=True)
    finally:
        output_end=time.monotonic_ns()
        if traffic_scan_log is not None:traffic_scan_log.close()
        if lidar_stats is not None:lib.bridge_lidar_stats(handle,lidar_stats)
        for _ in range(5):lib.bridge_command(handle,0.,0.,0,0);time.sleep(.05)
        observer.close();lib.bridge_close(handle);proc.close()
    result=dict(end=end,error=error,processed=count,tracking=good,lane=meta.get('lane',2),target_speed_mps=speed,target_speed_kmh=speed*3.6,profile='stage71' if stage71 else 'stage70' if stage70 else 'stage69' if stage69 else 'stage68' if stage68 else ('stage67' if stage67 else ('stage66' if stage66 else ('stage60_baseline' if baseline else ('accuracy' if accuracy else 'legacy')))),corner_target_kmh=7. if stage67 or stage68 or stage69 or stage70 or stage71 else (6. if stage66 or baseline else (3. if accuracy else (6. if speed>8./3.6+1e-9 else None))),scope='camera_c1_follow_brake_experimental' if lidar_control else ('camera_control_c1_monitor_only' if lidar_enabled else 'camera_only_experimental_moving_trial'),full_lap_verified=False)
    if lidar_stats is not None:
        n,bad,sim_ns,wall_ns,gap,age=map(int,lidar_stats)
        sim_hz=(n-1)*1e9/sim_ns if n>1 and sim_ns>0 else None
        wall_hz=(n-1)*1e9/wall_ns if n>1 and wall_ns>0 else None
        # Separate monitor gate; never feed ranges or status into camera steering.
        healthy=n>=2 and bad==0 and sim_hz is not None and 9.5<=sim_hz<=10.5 and gap<=200_000_000 and 0<=age<=500_000_000
        result.update(lidar_scan_frames=n,lidar_invalid_frames=bad,lidar_scan_hz_sim=sim_hz,
                      lidar_scan_hz_wall=wall_hz,lidar_max_sim_gap_ms=gap/1e6,
                      lidar_last_age_ms=age/1e6 if age>=0 else None,lidar_scan_status='PASS' if healthy else 'FAIL')
    else:result.update(lidar_scan_status='NOT_ENABLED')
    result.update(lidar_control_enabled=False,lidar_lane_change_allowed=False)
    if lidar_guard is not None:result.update(lidar_guard.evidence(),scan_dropout_events=scan_gate.events,scan_recovered_events=scan_gate.recovered,scan_recovery_wait_frames=scan_gate.wait_frames)
    if overtake_trial is not None:result.update(overtake_trial.evidence())
    wall=(output_end-output_start)/1e9 if output_start is not None else None
    sim=(last_output_stamp-first_output_stamp)/1e9 if first_output_stamp is not None and last_output_stamp is not None else None
    fps=moving_outputs/wall if wall and wall>0 else None
    from direct_receiver_fps import minimum_status,rounded_measurement
    result.update(control_only=fast_path,output_wall_seconds=wall,accepted_frame_commands=accepted,
                  moving_tracking_outputs=moving_outputs,output_fps_wall=fps,
                  processed_fps_wall=count/wall if wall and wall>0 else None,
                  command_fps_wall=accepted/wall if wall and wall>0 else None,
                  processed_fps_sim=(count-1)/sim if sim and sim>0 else None,
                  fps_target=50.,output_fps_rounded=rounded_measurement(fps),fps_status=minimum_status(fps,50.))
    if monitor is not None:result.update(monitor.evidence(),wide_recovery_frames=recovery_frames,two_lap_trial=True,supervisor_pose_wait_events=pose_wait_events,supervisor_pose_recoveries=pose_recovered,supervisor_pose_max_wait_s=pose_wait_max_s)
    if os.environ.get('TT02_TRAFFIC_MOVING')=='1':
        result.update(required_laps=2 if seconds>=150 else 0,trial_timeout_s=seconds,monitor_publish_fps=publish_hz,gazebo_render_mode_requested=os.environ.get('TT02_GZ_RENDER_MODE','default'),gazebo_gui_requested=os.environ.get('TT02_GUI','1'))
    if branch_control is not None:result.update(branch_selected_frames=branch_control.selected,branch_recovery_frames=branch_control.recovered,tight_guard_frames=branch_control.guarded,merge_raster_confirmed_frames=branch_control.raster_confirmed_frames,merge_fast_branch_frames=branch_control.fast_branch_frames,merge_reseed_attempts=branch_control.reseed_attempts,merge_reseed_frames=branch_control.reseed_frames,merge_common_prefix_frames=branch_control.common_frames,merge_near_only_attempts=branch_control.near_only_attempts,merge_near_only_frames=branch_control.near_only_frames,merge_raw_attempts=branch_control.raw_attempts,merge_raw_frames=branch_control.raw_frames)
    if yellow_guard is not None:result.update(yellow_guard.evidence())
    if speed6:result.update(pace_eligible_frames=pace_gate.enabled_frames,pace_blocked_frames=pace_gate.blocked_frames,pace_last_gate_reason=pace_gate.reason,pace_gate_reason_counts=pace_gate.reason_counts,pace_lateral_ignored_frames=pace_gate.lateral_ignored_frames,pace_parallel_side_ignored_frames=pace_gate.parallel_side_ignored_frames,pace_horizon_ignored_frames=pace_gate.horizon_ignored_frames,pace_horizon_reason_counts=pace_gate.horizon_reason_counts)
    from direct_receiver_fps import input_metrics
    result.update(input_metrics(rx_first,rx_last))
    result.update(speed6_profile=speed6,pace_target_kmh=6. if speed6 else None,pace_boost_frames=getattr(controller,'pace_boost_frames',0),
                  simulation_elapsed_s=sim,transport='direct',perception_backend='cuda',package_commit=meta['camera_sha'],
                  controller_revision={0:'stage73_direct_baseline',1:'stage73_direct_refine_r1',2:'stage73_direct_refine_r2',3:'stage73_direct_refine_r3',4:'stage73_direct_refine_r4',5:'stage73_direct_refine_r5',6:'stage73_direct_refine_r6',7:'stage73_direct_refine_r7',8:'stage73_direct_refine_r8',9:'stage73_direct_refine_r9',10:'stage73_direct_refine_r10',11:'stage73_direct_refine_r11',12:'stage73_direct_refine_r12'}[direct_refine],
                  straight_error_limited_frames=getattr(controller,'error_limited_frames',0),
                  straight_predictive_limited_frames=getattr(controller,'predictive_limited_frames',0),straight_r9_limited_frames=getattr(controller,'r9_limited_frames',0),straight_boost_planned_frames=getattr(controller,'straight_boost_planned_frames',0),early_normal_entries=getattr(controller,'early_normal_entries',0),early_fast_entries=getattr(controller,'early_fast_entries',0),
                  receiver_rate_basis='valid native receiver sequence span / estimated monotonic arrival span')
    startup=dict(first_camera=first_camera,first_moving_command=first_command,first_verified_motion=first_motion,
                 motion_status='PASS' if first_motion is not None else 'UNVERIFIED' if monitor is None else 'FAIL',
                 motion_required_progress_m=.10,termination=end,monitor_requested=bool(os.environ.get('TT02_CAMERA_MONITOR_FILE')),monitor_publisher_opened=observer_opened,
                 monitor_frames_published=observer.sent,monitor_frames_skipped=observer.skipped)
    (root/'startup_evidence.json').write_text(json.dumps(startup,indent=2))
    result.update(startup_motion_status=startup['motion_status'])
    (root/'run_summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
    if error:raise SystemExit(1)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);p.add_argument('--seconds',type=float,default=65.)
    p.add_argument('--speed-kmh',type=float,default=1.08)
    p.add_argument('--accuracy',action='store_true')
    p.add_argument('--stage66',action='store_true');p.add_argument('--stage60-baseline',action='store_true')
    p.add_argument('--stage67',action='store_true')
    p.add_argument('--stage68',action='store_true')
    p.add_argument('--stage69',action='store_true')
    p.add_argument('--stage70',action='store_true')
    p.add_argument('--stage71',action='store_true')
    a=p.parse_args()
    if not 1<=a.seconds<=(150 if a.accuracy or a.stage66 or a.stage60_baseline or a.stage67 or a.stage68 or a.stage69 or a.stage70 or a.stage71 else 90):raise ValueError('invalid test duration')
    run(a.root.resolve(),a.seconds,a.speed_kmh/3.6,a.accuracy,a.stage66,a.stage60_baseline,a.stage67,a.stage68,a.stage69,a.stage70,a.stage71)
