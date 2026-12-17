"""Isolated Gazebo transport/motor and HTTP startup smoke. No CUDA claim.

Only an empty pinned 100 m world is permitted. A bounded low-speed command
tests the real native bridge and hardware drive plugin, with fresh camera,
pose and the existing C1 brake guard. Not the autonomous R12 controller.
"""
import argparse,base64,ctypes as C,json,math,os,subprocess,sys,threading,time,urllib.request
from pathlib import Path
from types import SimpleNamespace
import cv2,numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from camera_monitor_io import CameraPublisher,CAPACITY
from c1_follow_guard import C1FollowGuard,ScanRecoveryGate

def get(url):
    with urllib.request.urlopen(url,timeout=.3) as r:return json.load(r)

def run(root):
    meta=json.loads((root/'mount.json').read_text())
    assert meta['mode']=='MOVING_EXPERIMENTAL' and meta['vehicle_profile']=='c1'
    assert meta['track']['name']=='track_3lane_100m'
    assert not (root/'traffic_fixture.json').exists(), 'diagnostic motion requires empty Gazebo track'
    result=dict(scope='actual native Gazebo transport and scripted low-speed motion; NOT autonomous CUDA departure',
                camera_frames=0,valid_lidar_scans=0,accepted_positive_commands=0,verified_displacement_m=0.,
                web_worker_ready=False,web_original_received=False,web_frame_received=False,web_positive_command_received=False)
    handle=None;publisher=None;server=None;thread=None;stop=threading.Event();lib=None
    try:
        file=root/'monitor_frames'
        with file.open('wb') as f:f.truncate(CAPACITY)
        os.environ['TT02_CAMERA_MONITOR_FILE']=str(file)
        publisher=CameraPublisher();assert publisher.enabled
        publisher.min_publish_interval=.15
        server=subprocess.Popen([sys.executable,str(Path(__file__).with_name('camera_monitor.py')),str(file),
                                 '--port','0','--instance','native-startup'],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
        url=server.stdout.readline().strip().split()[-1]
        assert url.startswith('http://127.0.0.1:')
        deadline=time.monotonic()+8.
        while time.monotonic()<deadline:
            try:
                h=get(url+'/health')
                if h['worker_ready'] and h['instance']=='native-startup':
                    result['web_worker_ready']=True;break
            except (OSError,ValueError):pass
            time.sleep(.05)
        assert result['web_worker_ready'], 'HTTP reader not ready'
        def web():
            while not stop.is_set():
                try:
                    for endpoint,key in (('/original','web_original_received'),('/frame','web_frame_received')):
                        m=get(url+endpoint)
                        if 'sequence' not in m:continue
                        if not result[key]:
                            image=cv2.imdecode(np.frombuffer(base64.b64decode(m['images']['original']),np.uint8),cv2.IMREAD_COLOR)
                            assert image is not None and image.size>0
                            result[key]=True
                        if endpoint=='/frame' and m.get('accepted') and m.get('active') and m.get('target_kmh',0)>0:
                            result['web_positive_command_received']=True
                except (OSError,ValueError,KeyError,AssertionError):pass
                stop.wait(.04)
        thread=threading.Thread(target=web,daemon=True);thread.start()
        lib=C.CDLL(str(root/'live_bridge.so'))
        ptr=C.c_void_p;ip=C.POINTER(C.c_int64);dp=C.POINTER(C.c_double)
        lib.bridge_open.argtypes=[C.c_char_p,C.c_char_p];lib.bridge_open.restype=ptr
        lib.bridge_read.argtypes=[ptr,ptr,ip,C.c_int64];lib.bridge_read.restype=C.c_int
        lib.bridge_trial_pose.argtypes=[ptr,dp,ip];lib.bridge_trial_pose.restype=C.c_int
        lib.bridge_enable_lidar.argtypes=[ptr];lib.bridge_enable_lidar.restype=C.c_int
        lib.bridge_read_lidar.argtypes=[ptr,dp,dp,ip,C.c_int64];lib.bridge_read_lidar.restype=C.c_int
        lib.bridge_command.argtypes=[ptr,C.c_double,C.c_double,C.c_int64,C.c_int64];lib.bridge_command.restype=C.c_int
        lib.bridge_close.argtypes=[ptr];lib.bridge_close.restype=None
        handle=lib.bridge_open(str(root/'startup_poses.csv').encode(),meta['world'].encode());assert handle
        assert lib.bridge_enable_lidar(handle)
        rgb=np.empty((1200,1920,3),np.uint8);info=(C.c_int64*4)()
        pose=(C.c_double*3)();pt=(C.c_int64*2)()
        ranges=(C.c_double*500)();angles=(C.c_double*2)();si=(C.c_int64*3)()
        guard=C1FollowGuard();gate=ScanRecoveryGate();last=0;initial=None;previous_speed=0.
        controller=SimpleNamespace(mode='NATIVE_STARTUP_DIAGNOSTIC',mode_reason='ISOLATED_SCRIPTED_COMMAND')
        end=time.monotonic()+45.
        while time.monotonic()<end:
            if not lib.bridge_read(handle,rgb.ctypes.data,info,last):
                time.sleep(.005);continue
            seq,stamp,age,bad=map(int,info);last=seq;received=time.monotonic_ns()
            result['camera_frames']+=1
            pose_ok=bool(lib.bridge_trial_pose(handle,pose,pt)) and 0<=pt[1]<=150_000_000
            if pose_ok and initial is not None:
                dx,dy=pose[0]-initial[0],pose[1]-initial[1]
                result['verified_displacement_m']=max(result['verified_displacement_m'],float(dx*math.cos(initial[2])+dy*math.sin(initial[2])))
            if result['verified_displacement_m']>=.10 and result['web_positive_command_received']:break
            got=lib.bridge_read_lidar(handle,ranges,angles,si,guard.seq)
            la=delta=float('inf')
            if got>=0:
                if got==1:guard.ingest(int(si[0]),int(si[1]),angles,ranges)
                la=si[2]/1e9;delta=(stamp-si[1])/1e9
            else:guard.valid=False
            result['valid_lidar_scans']=guard.scan_updates
            fresh=0<=age<=150_000_000 and pose_ok and gate.update(time.monotonic(),guard,la,delta) in ('READY','RECOVERED')
            # Maximum 0.25 m/s, no camera-derived lane changes, bounded test displacement.
            v,w,state=guard.apply(.25 if fresh and result['verified_displacement_m']<.20 else 0.,0.,'TRACKING',la,delta,previous_speed=previous_speed)
            final_age=age+time.monotonic_ns()-received
            if final_age>150_000_000:v=w=0.;state='STALE_FRAME'
            ok=bool(lib.bridge_command(handle,v,w,seq,final_age));previous_speed=v if ok else 0.
            if ok and v>0:
                if initial is None and pose_ok:initial=(float(pose[0]),float(pose[1]),float(pose[2]))
                result['accepted_positive_commands']+=1
            result.update(last_state=state,last_lidar_reason=guard.reason,last_scan_reason=guard.scan_reason,last_camera_age_ms=final_age/1e6)
            if time.monotonic()-publisher.last_publish>=publisher.min_publish_interval:
                image=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
                publisher.publish(seq,stamp,image,[],controller,v,w,state,0.,final_age,ok,None,None,bad,lidar_reason=guard.reason,lidar_guard=guard,lidar_age_ms=la*1000 if math.isfinite(la) else None)
        result['status']='PASS' if (result['camera_frames']>0 and result['valid_lidar_scans']>0
            and result['accepted_positive_commands']>0 and result['verified_displacement_m']>=.10
            and result['web_original_received'] and result['web_frame_received'] and result['web_positive_command_received']) else 'FAIL'
    except Exception as e:
        result.update(status='FAIL',error=f'{type(e).__name__}: {e}')
    finally:
        if handle:
            for _ in range(5):lib.bridge_command(handle,0.,0.,0,0);time.sleep(.04)
            lib.bridge_close(handle)
        stop.set()
        if thread is not None:thread.join(timeout=2.)
        if publisher is not None:publisher.close()
        if server is not None:
            server.terminate()
            try:server.wait(timeout=4.)
            except subprocess.TimeoutExpired:server.kill();server.wait()
        if (root/'monitor_frames').is_file():(root/'monitor_frames').unlink()
        (root/'native_startup_result.json').write_text(json.dumps(result,indent=2))
        print(json.dumps(result,indent=2),flush=True)
    return result['status']=='PASS'

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args()
    sys.exit(0 if run(a.root.resolve()) else 1)
