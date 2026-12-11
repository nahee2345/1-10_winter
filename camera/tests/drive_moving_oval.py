"""Live camera-only drive trial with timestamp and command evidence."""
import argparse,ctypes as C,csv,json,sys,time,os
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
from control_scale import analyse_control_scale
from directional_tracker import overlay
from moving_camera_control import CameraController,MAX_SPEED
from accuracy_camera_control import AccuracyController,STRAIGHT_SPEED
from stage66_camera_control import Stage66Controller
from stage67_camera_control import Stage67Controller
from stage68_camera_control import Stage68Controller
from stage70_camera_control import Stage70Controller
from stage71_camera_control import Stage71Controller
ROOT=Path(__file__).resolve().parents[1]
def run(root,seconds,speed=.30,accuracy=False,stage66=False,baseline=False,stage67=False,stage68=False,stage69=False,stage70=False,stage71=False,ros2=False,backend='cuda'):
    if ros2 and not stage71:raise ValueError('ROS2 trial requires Stage71 steering')
    if backend!='cuda' and not ros2:raise ValueError('CPU trial is explicit ROS2 CI only')
    if sum((accuracy,stage66,baseline,stage67,stage68,stage69,stage70,stage71))>1:raise ValueError('conflicting profiles')
    if accuracy and speed>STRAIGHT_SPEED+1e-9:raise ValueError('accuracy profile max 6 km/h')
    if not 0<speed<=(11./3.6 if stage69 or stage70 or stage71 else MAX_SPEED):raise ValueError('invalid target speed')
    meta=json.loads((root/'mount.json').read_text())
    if meta['mode']!='MOVING_EXPERIMENTAL':raise ValueError('not moving test world')
    if speed>float(meta.get('drive_speed_limit_mps',1.))+1e-9:
        raise ValueError('requested speed exceeds compiled drive limit; rebuild matching test world')
    cv2.setNumThreads(1)
    cv2.cvtColor(np.zeros((8,8,3),np.uint8),cv2.COLOR_BGR2LAB)
    lens=Lens('nominal',str(ROOT/'config/calibration_nominal_synthetic.json'))
    extent=tuple(meta['self_exclusion_m'])
    near=GroundBEV(lens.K,lens.size,.30,39.,1.,.8,.0025,self_exclusion=extent)
    wide=GroundBEV(lens.K,lens.size,.30,39.,3.5 if stage69 or stage70 or stage71 else 3.,1.5,.005,self_exclusion=extent)
    proj=None;det=None
    if backend=='cuda':
        proj=CudaProjection();det=CudaDetector(proj.cp,rolling=True)
        comp=CudaComponents(proj.cp,batched=True,paired=True,joint=True,rank_only=True)
        tracker=NativeTracker(compact=True)
        if ros2:worker=partial(analyse_control_scale,detector=det,tracker=tracker,finisher=comp.finish)
        else:worker=partial(analyse_scale,thinner=CudaThinner(proj.cp,paired=True,cropped=True),detector=det,tracker=tracker,finisher=comp.finish)
    else:
        worker=partial(analyse_control_scale,tracker=NativeTracker(compact=True))
    proc=ScaleProcessor(True);controller=Stage71Controller() if stage71 else Stage70Controller() if stage70 else Stage68Controller(fast=stage69) if stage68 or stage69 else (Stage67Controller() if stage67 else (Stage66Controller(baseline=baseline) if stage66 or baseline else (AccuracyController() if accuracy else CameraController())))
    if ros2:
        from ros_moving_io import RosMovingIO
        lib=RosMovingIO(root,meta['world']);handle=1
    else:
        lib=C.CDLL(str(root/'live_bridge.so'))
        lib.bridge_open.argtypes=[C.c_char_p,C.c_char_p];lib.bridge_open.restype=C.c_void_p
        lib.bridge_read.argtypes=[C.c_void_p,C.c_void_p,C.POINTER(C.c_int64),C.c_int64]
        lib.bridge_command.argtypes=[C.c_void_p,C.c_double,C.c_double,C.c_int64,C.c_int64]
        lib.bridge_close.argtypes=[C.c_void_p];lib.bridge_close.restype=None
        handle=lib.bridge_open(str(root/'poses.csv').encode(),meta['world'].encode())
        if not handle:raise RuntimeError('transport setup failed')
    rgb=np.empty((1200,1920,3),np.uint8);info=(C.c_int64*4)()
    last=0;start_stamp=None;started=time.monotonic();last_frame=started;count=0;good=0;loss=0
    end='WALL_TIMEOUT';last_wide=None;log=root/'perception.csv';error=None
    try:
        with log.open('w') as f,(root/'gpu_memory.csv').open('w') as mf:
            mem=csv.writer(mf);mem.writerow(['sequence','stamp_ns','device_free_bytes','device_total_bytes','pool_used_bytes','pool_total_bytes','released_bytes'])
            writer=csv.writer(f);writer.writerow(['sequence','stamp_ns','age_ms','near_paths','wide_paths','processing_ms','speed','yaw_rate','state','invalid_received','anchor_y_m','recovery_frames','command_curvature','control_mode','fit_offset_m','fit_heading_rad','steer_command_rad','preview_m','speed_limit_mps','lookahead_m','straight_stable_s','fast_stable_s','mode_reason','straight_hold_s','base_curvature','straight_blend','curve_distance_m','command_reason','near_bev_ms','near_segmentation_ms','near_trace_ms','wide_bev_ms','wide_segmentation_ms','wide_trace_ms'])
            while time.monotonic()-started<(1500 if backend=='cpu' else 450 if accuracy or stage66 or baseline or stage67 or stage68 or stage69 or stage70 or stage71 else 120):
                if not lib.bridge_read(handle,rgb.ctypes.data,info,last):
                    if time.monotonic()-last_frame>.25:
                        lib.bridge_command(handle,0.,0.,0,0)
                        if count and time.monotonic()-last_frame>2:end='IMAGE_TIMEOUT';break
                    time.sleep(.002);continue
                received=time.monotonic_ns();seq,stamp,age,bad=info;last=seq;last_frame=time.monotonic()
                if start_stamp is None:start_stamp=stamp
                if (stamp-start_stamp)/1e9>=seconds:end='TIME_LIMIT';break
                if age>150_000_000:
                    lib.bridge_command(handle,0.,0.,0,0);controller.speed=0.
                    if ros2:lib.record_drop(seq,stamp,age,'STALE_BEFORE_PROCESSING')
                    continue
                im=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
                do_wide=accuracy or stage66 or stage67 or stage68 or stage69 or stage70 or stage71 or speed>8./3.6+1e-9 or count%2==0
                t=time.perf_counter()
                if proj is not None:
                    scales,_,_,_=proc.run_projected(proj.frame,im,lens,lens.rect_valid,near,wide if do_wide else None,False,det,'bright',worker)
                else:
                    rect=lens.rectify(lens.inject(im))
                    scales=proc.run(near,wide if do_wide else None,rect,lens.rect_valid,'bright',worker)
                paths=scales[0]['paths']['paths']
                if do_wide:last_wide=scales[1]
                v,w,state=controller.update(paths,speed,scales[1]['paths']['paths'] if do_wide else [],stamp)
                elapsed=(time.perf_counter()-t)*1000
                age+=time.monotonic_ns()-received
                if age>150_000_000:
                    v=w=0.;state='STALE_FRAME';controller.speed=0.
                    lib.bridge_command(handle,0.,0.,0,0)
                    reason='PROCESSING_DEADLINE'
                elif not lib.bridge_command(handle,v,w,seq,age):
                    v=w=0.;state='COMMAND_REJECTED';controller.speed=0.
                    reason=getattr(lib,'last_reason','NATIVE_REJECTED')
                else:reason=getattr(lib,'last_reason','PUBLISHED')
                if state in ('TRACKING','RECOVERING_WIDE'):good+=1;loss=0
                else:loss+=1
                writer.writerow([seq,stamp,age/1e6,len(paths),len(last_wide['paths']['paths']) if do_wide else '',elapsed,v,w,state,bad,controller.anchor,controller.recovery,w/v if v else 0.,getattr(controller,'mode',''),getattr(controller,'offset',None),getattr(controller,'heading',None),float(np.arctan(.257*w/v)) if v else 0.,getattr(controller,'preview_m',None),getattr(controller,'speed_limit_mps',None),getattr(controller,'lookahead_m',None),getattr(controller,'stable_time',None),getattr(controller,'fast_stable_time',None),getattr(controller,'mode_reason',None),getattr(controller,'hold_s',None),getattr(controller,'raw_k',None),getattr(controller,'blend',None),getattr(controller,'curve_distance_m',None),reason,*[scales[i]['timing'].get(name+'_'+key+'_ms') if i<len(scales) else None for i,name in enumerate(('near','wide')) for key in ('bev','segmentation','trace')]])
                if ros2:lib.debug(scales,paths,scales[1]['paths']['paths'],near.resolution,wide.resolution,state=='TRACKING')
                count+=1
                if count%(120 if ros2 else 30)==1:
                    if proj is not None:mem.writerow([seq,stamp,*memory_sample(proj.cp,trim=True)]);mf.flush()
                    cv2.imwrite(str(root/'latest_camera.jpg'),im)
                    cv2.imwrite(str(root/'latest_near.png'),overlay(scales[0]['im'],paths,near.resolution))
                    if last_wide is not None:cv2.imwrite(str(root/'latest_wide.png'),overlay(last_wide['im'],last_wide['paths']['paths'],wide.resolution))
                    f.flush();print('frame',count,'state',state,'speed',v,'paths',len(paths),flush=True)
                if loss in ((15,) if ros2 else (1,15)):
                    cv2.imwrite(str(root/f'loss_{loss}_camera.jpg'),im)
                    cv2.imwrite(str(root/f'loss_{loss}_near.png'),overlay(scales[0]['im'],paths,near.resolution))
                    if last_wide is not None:cv2.imwrite(str(root/f'loss_{loss}_wide.png'),overlay(last_wide['im'],last_wide['paths']['paths'],wide.resolution))
                    (root/f'loss_{loss}_paths.json').write_text(json.dumps(dict(sequence=seq,stamp_ns=stamp,state=state,anchor=controller.anchor,near=paths,wide=last_wide['paths']['paths'] if do_wide else []),indent=2))
                if loss>=15:end='PERCEPTION_LOSS';break
    except Exception as exc:
        error=f'{type(exc).__name__}: {exc}'
        oom=proj is not None and (isinstance(exc,proj.cp.cuda.memory.OutOfMemoryError) or (isinstance(exc,proj.cp.cuda.runtime.CUDARuntimeError) and getattr(exc,'status',None)==2))
        end='GPU_OOM' if oom else 'CONTROLLER_ERROR'
        print(error,file=sys.stderr,flush=True)
    finally:
        for _ in range(5):lib.bridge_command(handle,0.,0.,0,0);time.sleep(.05)
        lib.bridge_close(handle);proc.close()
    result=dict(end=end,error=error,processed=count,tracking=good,lane=meta.get('lane',2),target_speed_mps=speed,target_speed_kmh=speed*3.6,transport='ros2' if ros2 else 'native',compute_backend=backend,profile='stage72' if ros2 else 'stage71' if stage71 else 'stage70' if stage70 else 'stage69' if stage69 else 'stage68' if stage68 else ('stage67' if stage67 else ('stage66' if stage66 else ('stage60_baseline' if baseline else ('accuracy' if accuracy else 'legacy')))),corner_target_kmh=7. if stage67 or stage68 or stage69 or stage70 or stage71 else (6. if stage66 or baseline else (3. if accuracy else (6. if speed>8./3.6+1e-9 else None))),scope='camera_only_experimental_moving_trial',full_lap_verified=False)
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
    p.add_argument('--ros2',action='store_true');p.add_argument('--backend',choices=['cuda','cpu'],default='cuda')
    a=p.parse_args()
    if not 1<=a.seconds<=(150 if a.accuracy or a.stage66 or a.stage60_baseline or a.stage67 or a.stage68 or a.stage69 or a.stage70 or a.stage71 else 90):raise ValueError('invalid test duration')
    run(a.root.resolve(),a.seconds,a.speed_kmh/3.6,a.accuracy,a.stage66,a.stage60_baseline,a.stage67,a.stage68,a.stage69,a.stage70,a.stage71,a.ros2,a.backend)
