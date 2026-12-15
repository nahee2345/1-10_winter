"""Snapshot data and nonblocking monitor isolation, synthetic only."""
import os,sys,tempfile,fcntl
from pathlib import Path
from types import SimpleNamespace
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
from camera_monitor_io import CameraPublisher,CameraReader,CAPACITY,classify
from camera_monitor import overlay,jpeg
a=[[.3,0],[.5,0],[.9,0],[1.2,0]]
assert [x["role"] for x in classify([a,[[x,y+.45] for x,y in a],[[x,y-.45] for x,y in a]],a)]==["current_match","left","right"]
with tempfile.TemporaryDirectory() as tmp:
    path=Path(tmp)/"frames"
    with path.open("wb") as f:f.truncate(CAPACITY)
    os.environ["TT02_CAMERA_MONITOR_FILE"]=str(path)
    p=CameraPublisher();r=CameraReader(path)
    im=np.zeros((20,30,3),np.uint8);mask=np.zeros((20,30),np.uint8)
    q=dict(scale="near",im=im,result=dict(center=mask,yellow=mask),paths=dict(paths=[dict(points_xy_m=a)]))
    c=SimpleNamespace(monitor_near=a,monitor_wide=None,mode="STRAIGHT",mode_reason="BASE")
    args=(1,1000000000,im,[q],c,2.,.2,"TRACKING",15.,20000000,True,None,None,0)
    fcntl.flock(r.fd,fcntl.LOCK_SH)
    p.publish(*args);assert p.skipped==1
    fcntl.flock(r.fd,fcntl.LOCK_UN)
    p.publish(*args);m,imgs=r.read()
    assert m["selected_near"][0]==[.4285,0.] and m["lidar"]["status"]=="NOT_CONNECTED" and m["overtake_path"] is None
    assert np.array_equal(imgs["original"],im) and r.read() is None
    assert jpeg(overlay(im,mask,mask,m["near"],m["selected_near"],.0025,m["command_k"]),30)
    args_stop=list(args);args_stop[0]=3;args_stop[5]=0.;args_stop[6]=0.;args_stop[7]="LIDAR_OBSTACLE_STOP"
    p.publish(*args_stop,camera_state="TRACKING",camera_speed=2.,lidar_reason="LIDAR_OBSERVED_STOP");m,_=r.read();assert not m["active"] and m["selected_near"] and m["command_k"] is None and m["camera_target_kmh"]==7.2
    args2=list(args);args2[0]=2;args2[5]=0.;args2[6]=0.;args2[7]="STALE_FRAME"
    p.publish(*args2);m,_=r.read();assert not m["active"] and m["selected_near"]==[]
    g=SimpleNamespace(valid=True,points=np.array([[.577,0.],[.577,.02]]),gap=.2,cap=1.,masked_count=214,seq=4)
    args2[0]=4;p.publish(*args2,lidar_guard=g,lidar_age_ms=50.);m,imgs=r.read()
    assert m["lidar"]["status"]=="VALID" and abs(m["lidar"]["nearest_clearance_m"]-.2)<1e-8
    assert len(m["lidar"]["objects"])==1 and np.array_equal(imgs["original"],im)
    args2[0]=5;p.publish(*args2,lidar_guard=g,lidar_age_ms=250.);m,imgs=r.read()
    assert m["lidar"]["status"]=="STALE_OR_INVALID" and np.array_equal(imgs["original"],im)
    r.close();p.close()
print("Camera snapshot, selected path, lock skip and stale command checks PASS")
