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
    cpu_ci=os.environ.get('TT02_DIRECT_CPU_CI')=='1'
    proj=None;det=None
    if not cpu_ci:
        proj=CudaProjection();det=CudaDetector(proj.cp,rolling=True)
        comp=CudaComponents(proj.cp,batched=True,paired=True,joint=True,rank_only=True)
    fast_path=os.environ.get('TT02_CONTROL_ONLY')=='1'
    if cpu_ci:
        if not fast_path or not stage71:raise ValueError('CPU CI requires control-only Stage71')
        from control_scale import analyse_control_scale
        worker=partial(analyse_control_scale,tracker=NativeTracker(compact=True))
    elif fast_path:
        if not stage71:raise ValueError('control-only mode requires Stage71')
        from control_scale import analyse_control_scale
        worker=partial(analyse_control_scale,detector=det,tracker=NativeTracker(compact=True),finisher=comp.finish)
    else:
        worker=partial(analyse_scale,thinner=CudaThinner(proj.cp,paired=True,cropped=True),
                       detector=det,tracker=NativeTracker(compact=True),finisher=comp.finish)
    # Avoid first-frame OpenCV color conversion initialization in timing.
    if fast_path:cv2.cvtColor(np.zeros((8,8,3),np.uint8),cv2.COLOR_BGR2LAB)
    proc=ScaleProcessor(True);controller=Stage71Controller() if stage71 else Stage70Controller() if stage70 else Stage68Controller(fast=stage69) if stage68 or stage69 else (Stage67Controller() if stage67 else (Stage66Controller(baseline=baseline) if stage66 or baseline else (AccuracyController() if accuracy else CameraController())))
    lib=C.CDLL(str(root/'live_bridge.so'))
    lib.bridge_open.argtypes=[C.c_char_p,C.c_char_p];lib.bridge_open.restype=C.c_void_p
    lib.bridge_read.argtypes=[C.c_void_p,C.c_void_p,C.POINTER(C.c_int64),C.c_int64]
    lib.bridge_command.argtypes=[C.c_void_p,C.c_double,C.c_double,C.c_int64,C.c_int64]
    lib.bridge_close.argtypes=[C.c_void_p];lib.bridge_close.restype=None
    handle=lib.bridge_open(str(root/'poses.csv').encode(),meta['world'].encode())
    if not handle:raise RuntimeError('transport setup failed')
    monitor=None;recovery_frames=0;last_anchor=None;branch_control=None
    if os.environ.get('TT02_VARIABLE_BRANCH')=='1':
        if not stage71 or meta.get('track',{}).get('model')!='track_variable_100m':raise ValueError('branch mode requires variable track Stage71')
        from variable_branch_control import BranchControl
        branch_control=BranchControl(controller)
    if os.environ.get('TT02_TWO_LAP_TRIAL')=='1':
        if not stage71 or meta.get('track',{}).get('name')!='track_3lane_100m':raise ValueError('two-lap supervisor requires 100m Stage71')
        sys.path.insert(0,str(Path(__file__).resolve().parent))
        from track100m_trial import TrialMonitor,recover_current_wide
        monitor=TrialMonitor(root)
        if cpu_ci:monitor.required_laps=1
        lib.bridge_trial_pose.argtypes=[C.c_void_p,C.POINTER(C.c_double),C.POINTER(C.c_int64)];lib.bridge_trial_pose.restype=C.c_int
        pose=(C.c_double*3)();pose_times=(C.c_int64*2)()
    rgb=np.empty((1200,1920,3),np.uint8);info=(C.c_int64*4)()
    last=0;start_stamp=None;started=time.monotonic();last_frame=started;count=0;good=0;loss=0
    end='WALL_TIMEOUT';last_wide=None;log=root/'perception.csv';error=None
    output_start=None;output_end=None;accepted=0;moving_outputs=0;first_output_stamp=None;last_output_stamp=None
    rx_first=rx_last=None
    merge_guard=None;loss_start=None;reseeded_frames=0;reseed_attempts=0
    guard_version=os.environ.get('TT02_DIRECT_MERGE_GUARD','0')
    if guard_version in ('1','2','3'):
        if guard_version=='3':
            from direct_merge_guard_v3 import MergeGuard,observed_points
        elif guard_version=='2':
            from direct_merge_guard_v2 import MergeGuard,observed_points
        else:
            from direct_merge_guard import MergeGuard,observed_points
        merge_guard=MergeGuard()
    try:
        with log.open('w') as f,(root/'gpu_memory.csv').open('w') as mf:
            mem=csv.writer(mf);mem.writerow(['sequence','stamp_ns','device_free_bytes','device_total_bytes','pool_used_bytes','pool_total_bytes','released_bytes'])
            writer=csv.writer(f);writer.writerow(['sequence','stamp_ns','age_ms','near_paths','wide_paths','processing_ms','speed','yaw_rate','state','invalid_received','anchor_y_m','recovery_frames','command_curvature','control_mode','fit_offset_m','fit_heading_rad','steer_command_rad','preview_m','speed_limit_mps','lookahead_m','straight_stable_s','fast_stable_s','mode_reason','straight_hold_s','base_curvature','straight_blend','curve_distance_m','merge_guard_reason','yellow_predicted_clearance_m','yellow_point_count','guard_horizon_m','guard_ms','guard_initial_clearance_m','guard_future_clearance_m','offset_candidates_total','offset_rejected_total','guide_reason','merge_reseeded'])
            while time.monotonic()-started<(1500 if cpu_ci else 450 if accuracy or stage66 or baseline or stage67 or stage68 or stage69 or stage70 or stage71 else 120):
                if monitor is not None:
                    ready=lib.bridge_trial_pose(handle,pose,pose_times)
                    if ready and 0<=pose_times[1]<=150_000_000:
                        stop=monitor.update(*pose,pose_times[0])
                        if stop:
                            end=stop;lib.bridge_command(handle,0.,0.,0,0)
                            if count and stop=='YELLOW_BOUNDARY_ENVELOPE':
                                cv2.imwrite(str(root/'boundary_camera.jpg'),im)
                                cv2.imwrite(str(root/'boundary_near.png'),overlay(scales[0]['im'],paths,near.resolution))
                                cv2.imwrite(str(root/'boundary_wide.png'),overlay(scales[1]['im'],scales[1]['paths']['paths'],wide.resolution))
                                cv2.imwrite(str(root/'boundary_yellow_near.png'),scales[0]['result']['yellow'])
                                cv2.imwrite(str(root/'boundary_yellow_wide.png'),scales[1]['result']['yellow'])
                                (root/'boundary_paths.json').write_text(json.dumps(dict(near=paths,wide=scales[1]['paths']['paths'],pose=list(pose),stamp=stamp,guard_reason=merge_guard.reason if merge_guard else None,predicted_clearance_m=merge_guard.predicted if merge_guard else None,yellow_points=yellow.tolist() if yellow is not None else []),indent=2))
                            break
                    else:
                        lib.bridge_command(handle,0.,0.,0,0)
                        if count and (not cpu_ci or moving_outputs or time.monotonic()-started>10):end='SUPERVISOR_POSE_TIMEOUT';break
                        time.sleep(.002);continue
                if not lib.bridge_read(handle,rgb.ctypes.data,info,last):
                    if time.monotonic()-last_frame>.25:
                        lib.bridge_command(handle,0.,0.,0,0)
                        if count and time.monotonic()-last_frame>2:end='IMAGE_TIMEOUT';break
                    time.sleep(.002);continue
                received=time.monotonic_ns();seq,stamp,age,bad=info;last=seq;last_frame=time.monotonic()
                rx_last=(int(seq),int(received-age),int(stamp))
                if rx_first is None:rx_first=rx_last
                if start_stamp is None:start_stamp=stamp
                if (stamp-start_stamp)/1e9>=seconds:end='TIME_LIMIT';break
                if age>150_000_000:lib.bridge_command(handle,0.,0.,seq,age);continue
                if output_start is None:output_start=time.monotonic_ns();first_output_stamp=stamp
                im=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
                do_wide=accuracy or stage66 or stage67 or stage68 or stage69 or stage70 or stage71 or speed>8./3.6+1e-9 or count%2==0
                t=time.perf_counter()
                if cpu_ci:
                    rect=lens.rectify(lens.inject(im))
                    scales=proc.run(near,wide if do_wide else None,rect,lens.rect_valid,'bright',worker)
                else:
                    scales,_,_,_=proc.run_projected(proj.frame,im,lens,lens.rect_valid,near,wide if do_wide else None,False,det,'bright',worker)
                paths=scales[0]['paths']['paths']
                if do_wide:last_wide=scales[1]
                previous_anchor=branch_control.anchor if branch_control is not None else controller.anchor
                wp=scales[1]['paths']['paths'] if do_wide else []
                reseeded=False
                if guard_version=='3' and merge_guard is not None and merge_guard.last_good is not None and 0<stamp-merge_guard.last_good<=500_000_000:
                    from moving_camera_control import candidates
                    if not any(abs(a[0,1])<=.20 for a in candidates(paths)):
                        from merge_seed import central_seed
                        reseed_attempts+=1
                        p=central_seed(scales[0]['result']['center'],scales[0]['valid'],near.resolution,previous_anchor)
                        if p is not None:
                            q=central_seed(scales[1]['result']['center'],scales[1]['valid'],wide.resolution,previous_anchor) if do_wide else None
                            paths=[p];wp=[q] if q is not None else []
                            reseeded=True;reseeded_frames+=1
                v,w,state=(branch_control or controller).update(paths,min(speed,.55) if reseeded else speed,wp,stamp)
                if branch_control is not None:
                    if state=='RECOVERING_WIDE':recovery_frames+=1
                elif monitor is not None:
                    if state=='TRACKING':last_anchor=controller.anchor
                    elif state=='CENTRAL_PATH_UNCERTAIN':
                        recovered=recover_current_wide(scales[1]['paths']['paths'],last_anchor,speed)
                        if recovered is not None:
                            v,w=recovered;state='RECOVERING_WIDE';recovery_frames+=1
                    # If no current confirmed path, keep zero command and observe.
                guard_ms=0.;yellow=None
                if merge_guard is not None:
                    guard_start=time.perf_counter()
                    yellow=observed_points(scales,near.resolution,wide.resolution)
                    if reseeded and len(yellow)<8:v=w=0.;state='YELLOW_PATH_UNSAFE'
                    before=(v,w,state)
                    v,w,state=merge_guard.apply(v,w,state,paths,wp,yellow,stamp,previous_anchor)
                    controller.speed=v
                    if branch_control is not None:branch_control.v=v
                    if v>0:
                        if branch_control is not None:branch_control.previous_k=w/v
                        if before[0]<=0 or abs(w/v-before[1]/before[0])>.001:
                            controller.delta=float(np.arctan(.257*w/v));controller.reset_straight()
                    else:
                        controller.reset_straight();controller.delta=0.
                    if state=='RECOVERING_WIDE' and before[2]!='RECOVERING_WIDE':recovery_frames+=1
                    guard_ms=(time.perf_counter()-guard_start)*1000
                elapsed=(time.perf_counter()-t)*1000
                age+=time.monotonic_ns()-received
                if age>150_000_000:v=w=0.;state='STALE_FRAME';controller.speed=0.
                if state=='STALE_FRAME' and branch_control is not None:branch_control.v=0.;branch_control.stamp=None
                command_ok=lib.bridge_command(handle,v,w,seq,age)
                if not command_ok:v=w=0.;state='COMMAND_REJECTED';controller.speed=0.
                if not command_ok and branch_control is not None:branch_control.v=0.;branch_control.stamp=None
                if command_ok:
                    accepted+=1
                    if v>0 and state in ('TRACKING','RECOVERING_WIDE'):moving_outputs+=1
                last_output_stamp=stamp
                if state in ('TRACKING','RECOVERING_WIDE') and v>0:
                    good+=1;loss=0;loss_start=None
                else:
                    loss+=1
                    if loss_start is None:loss_start=stamp
                writer.writerow([seq,stamp,age/1e6,len(paths),len(last_wide['paths']['paths']) if do_wide else '',elapsed,v,w,state,bad,controller.anchor,controller.recovery,w/v if v else 0.,getattr(controller,'mode',''),getattr(controller,'offset',None),getattr(controller,'heading',None),float(np.arctan(.257*w/v)) if v else 0.,getattr(controller,'preview_m',None),getattr(controller,'speed_limit_mps',None),getattr(controller,'lookahead_m',None),getattr(controller,'stable_time',None),getattr(controller,'fast_stable_time',None),getattr(controller,'mode_reason',None),getattr(controller,'hold_s',None),getattr(controller,'raw_k',None),getattr(controller,'blend',None),getattr(controller,'curve_distance_m',None),merge_guard.reason if merge_guard else None,merge_guard.predicted if merge_guard else None,merge_guard.point_count if merge_guard else None,merge_guard.horizon if merge_guard else None,guard_ms,getattr(merge_guard,'initial_clearance',None),getattr(merge_guard,'future_clearance',None),getattr(merge_guard,'candidates',None),getattr(merge_guard,'rejected',None),getattr(merge_guard,'guide_reason',None),int(reseeded)])
                count+=1
                if count%(120 if fast_path else 30)==1:
                    if not cpu_ci:mem.writerow([seq,stamp,*memory_sample(proj.cp,trim=True)]);mf.flush()
                    cv2.imwrite(str(root/'latest_camera.jpg'),im)
                    cv2.imwrite(str(root/'latest_near.png'),overlay(scales[0]['im'],paths,near.resolution))
                    if last_wide is not None:cv2.imwrite(str(root/'latest_wide.png'),overlay(last_wide['im'],last_wide['paths']['paths'],wide.resolution))
                    f.flush();print('frame',count,'state',state,'speed',v,'paths',len(paths),flush=True)
                if loss in (1,15):
                    cv2.imwrite(str(root/f'loss_{loss}_camera.jpg'),im)
                    cv2.imwrite(str(root/f'loss_{loss}_near.png'),overlay(scales[0]['im'],paths,near.resolution))
                    if last_wide is not None:cv2.imwrite(str(root/f'loss_{loss}_wide.png'),overlay(last_wide['im'],last_wide['paths']['paths'],wide.resolution))
                    (root/f'loss_{loss}_paths.json').write_text(json.dumps(dict(sequence=seq,stamp_ns=stamp,state=state,anchor=controller.anchor,near=paths,wide=last_wide['paths']['paths'] if do_wide else []),indent=2))
                if merge_guard is not None and loss_start is not None and stamp-loss_start>=2_000_000_000:
                    end='YELLOW_PATH_UNSAFE' if state=='YELLOW_PATH_UNSAFE' else 'PERCEPTION_LOSS'
                    lib.bridge_command(handle,0.,0.,0,0)
                    cv2.imwrite(str(root/'terminal_loss_camera.jpg'),im)
                    cv2.imwrite(str(root/'terminal_loss_yellow_near.png'),scales[0]['result']['yellow'])
                    (root/'terminal_loss_paths.json').write_text(json.dumps(dict(state=state,stamp=stamp,near=paths,wide=wp,guard_reason=merge_guard.reason,predicted_clearance_m=merge_guard.predicted,yellow_points=yellow.tolist(),branch_reason=getattr(branch_control,'reason',None)),indent=2))
                    break
                if loss>=15 and monitor is None:end='PERCEPTION_LOSS';break
    except Exception as exc:
        error=f'{type(exc).__name__}: {exc}'
        oom=proj is not None and (isinstance(exc,proj.cp.cuda.memory.OutOfMemoryError) or (isinstance(exc,proj.cp.cuda.runtime.CUDARuntimeError) and getattr(exc,'status',None)==2))
        end='GPU_OOM' if oom else 'CONTROLLER_ERROR'
        print(error,file=sys.stderr,flush=True)
    finally:
        output_end=time.monotonic_ns()
        for _ in range(5):lib.bridge_command(handle,0.,0.,0,0);time.sleep(.05)
        lib.bridge_close(handle);proc.close()
    result=dict(end=end,error=error,processed=count,tracking=good,lane=meta.get('lane',2),target_speed_mps=speed,target_speed_kmh=speed*3.6,profile='stage71' if stage71 else 'stage70' if stage70 else 'stage69' if stage69 else 'stage68' if stage68 else ('stage67' if stage67 else ('stage66' if stage66 else ('stage60_baseline' if baseline else ('accuracy' if accuracy else 'legacy')))),corner_target_kmh=7. if stage67 or stage68 or stage69 or stage70 or stage71 else (6. if stage66 or baseline else (3. if accuracy else (6. if speed>8./3.6+1e-9 else None))),scope='camera_only_experimental_moving_trial',full_lap_verified=False)
    wall=(output_end-output_start)/1e9 if output_start is not None else None
    sim=(last_output_stamp-first_output_stamp)/1e9 if first_output_stamp is not None and last_output_stamp is not None else None
    fps=moving_outputs/wall if wall and wall>0 else None
    result.update(control_only=fast_path,output_wall_seconds=wall,accepted_frame_commands=accepted,
                  moving_tracking_outputs=moving_outputs,output_fps_wall=fps,
                  processed_fps_wall=count/wall if wall and wall>0 else None,
                  command_fps_wall=accepted/wall if wall and wall>0 else None,
                  processed_fps_sim=(count-1)/sim if sim and sim>0 else None,
                  fps_target=50.,fps_status='PASS' if fps is not None and fps>=50. else 'FAIL')
    if monitor is not None:result.update(monitor.evidence(),wide_recovery_frames=recovery_frames,two_lap_trial=not cpu_ci,cpu_one_lap_trial=cpu_ci)
    if branch_control is not None:result.update(branch_selected_frames=branch_control.selected,branch_recovery_frames=branch_control.recovered,tight_guard_frames=branch_control.guarded)
    if merge_guard is not None:result.update(merge_guard.evidence(),merge_reseeded_frames=reseeded_frames,merge_reseed_attempts=reseed_attempts)
    from transport_fps import input_metrics
    result.update(input_metrics(rx_first,rx_last))
    result.update(transport='direct',perception_backend='cpu_ci' if cpu_ci else 'cuda',controller_revision='stage73_merge_reseed_v4' if guard_version=='3' else ('stage73_offset_arc_v2' if guard_version=='2' else ('stage73_merge_guard' if merge_guard is not None else 'stage73_branch')),
                  baseline_source_sha='f10bc3367cc54956c7f68aee7223b2167fd6b14a',package_commit=meta['camera_sha'])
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
