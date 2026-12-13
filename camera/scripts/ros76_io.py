"""ROS 2 image/command I/O. Native handle is evaluation-only; no native drive."""
import ctypes as C
import math,time,threading,csv,os
from pathlib import Path
from array import array
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import Image
from geometry_msgs.msg import Vector3Stamped,PoseStamped,Point
from nav_msgs.msg import Path as RosPath
from visualization_msgs.msg import Marker,MarkerArray
from std_msgs.msg import Empty,Float64
from diagnostic_msgs.msg import DiagnosticArray,DiagnosticStatus,KeyValue
from ros_image_codec import decode_rgb,encode_bgr
from command_pair import AGE_NS,FRAME,WHEELBASE,MAX_STEER,fresh
from moving_camera_control import CAMERA_X
from directional_tracker import overlay

class RosIO:
    def __init__(self,root,speed):
        self.limit=speed;self.lock=threading.Lock();self.frame=None;self.seq=0;self.bad=0;self.stamp=0
        self.read_seq=0;self.read_stamp=0;self.debug_at=0.;self.debug_slot=None
        self.closed=False;self.debug_errors=0;self.previous_pose=None;self.actual_speed=None
        rclpy.init()
        self.node=Node('stage76_camera_control',parameter_overrides=[Parameter('use_sim_time',value=True)])
        img=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        cmd=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE)
        self.image_backend=os.environ.get('TT02_ROS_IMAGE_BACKEND','intra')
        self.native=None
        if self.image_backend in ('native','intra'):
            from ros76_native_rx import NativeImage
            self.native=NativeImage(root,intra=self.image_backend=='intra')
        elif self.image_backend=='python':self.sub=self.node.create_subscription(Image,'/camera/image_raw',self.on_image,img)
        else:raise ValueError('unknown ROS image backend')
        self.speed=self.node.create_publisher(Vector3Stamped,'/control/target_speed',cmd)
        self.steer=self.node.create_publisher(Vector3Stamped,'/control/steering',cmd)
        self.stop=self.node.create_publisher(Empty,'/control/stop',cmd)
        self.images={k:self.node.create_publisher(Image,t,img) for k,t in (
            ('near','/camera/bev/near'),('wide','/camera/bev/wide'),
            ('white','/camera/white_mask'),('yellow','/camera/yellow_mask'))}
        self.target=self.node.create_publisher(RosPath,'/planning/target_path',img)
        self.candidates=self.node.create_publisher(MarkerArray,'/planning/candidates',img)
        self.vehicle=self.node.create_publisher(Float64,'/vehicle/speed',img)
        self.diag=self.node.create_publisher(DiagnosticArray,'/diagnostics/camera',img)
        self.file=(root/'ros_input_drops.csv').open('w');self.log=csv.writer(self.file)
        self.log.writerow(['sequence','stamp_ns','age_ms','reason','clock_ns'])
        self.executor=SingleThreadedExecutor();self.executor.add_node(self.node)
        self.thread=threading.Thread(target=self.executor.spin,daemon=True);self.thread.start()
        self.debug_thread=threading.Thread(target=self.debug_loop,daemon=True);self.debug_thread.start()
    def on_image(self,m):
        stamp=m.header.stamp.sec*1_000_000_000+m.header.stamp.nanosec
        with self.lock:
            if stamp<=self.stamp or m.height!=1200 or m.width!=1920 or m.encoding not in ('rgb8','bgr8') or m.step!=5760 or len(m.data)!=6912000:
                self.bad+=1;return
            self.stamp=stamp;self.seq+=1;self.frame=(m,self.seq,stamp,time.monotonic_ns(),self.bad)
    def ready(self,timeout=15.):
        until=time.monotonic()+timeout
        while time.monotonic()<until and rclpy.ok():
            if self.native is not None:has_image=self.native.ready()
            else:
                with self.lock:has_image=self.frame is not None
            if has_image and self.node.get_clock().now().nanoseconds>0 and self.speed.get_subscription_count() and self.steer.get_subscription_count() and self.stop.get_subscription_count():return True
            time.sleep(.02)
        return False
    def read(self,_handle,dst,info,last):
        if self.native is not None:
            if not self.native.read(dst,info,last):return 0
            self.read_seq,self.read_stamp=info[0],info[1]
            return 1
        with self.lock:f=self.frame
        if f is None or f[1]<=last:return 0
        m,seq,stamp,arrival,bad=f
        rgb=decode_rgb(m);C.memmove(dst,rgb.ctypes.data,rgb.nbytes)
        info[0],info[1],info[2],info[3]=seq,stamp,time.monotonic_ns()-arrival,bad
        self.read_seq=seq;self.read_stamp=stamp
        return 1
    def header(self,msg,stamp,frame=FRAME):
        msg.header.frame_id=frame;msg.header.stamp.sec=int(stamp//1_000_000_000);msg.header.stamp.nanosec=int(stamp%1_000_000_000)
    def command(self,_handle,v,w,seq,age):
        if seq==0:
            self.stop.publish(Empty());return int(v==0. and w==0.)
        angle=math.atan(WHEELBASE*w/v) if v>0 else 0.
        now=self.node.get_clock().now().nanoseconds
        reason=None
        if seq!=self.read_seq:reason='SEQUENCE_MISMATCH'
        elif not 0<=age<=AGE_NS:reason='WALL_AGE'
        elif not fresh(self.read_stamp,now):reason='CLOCK_AGE'
        elif not (math.isfinite(v) and math.isfinite(w) and 0<=v<=self.limit+1e-9 and abs(angle)<=MAX_STEER+1e-9 and (v>0 or w==0.)):reason='COMMAND_RANGE'
        if reason:
            self.log.writerow([seq,self.read_stamp,age/1e6,reason,now]);self.file.flush()
            self.stop.publish(Empty());return 0
        a=Vector3Stamped();b=Vector3Stamped();self.header(a,self.read_stamp);self.header(b,self.read_stamp)
        a.vector.x=float(v);b.vector.x=float(angle);self.speed.publish(a);self.steer.publish(b)
        return 1
    def debug(self,scales,near_res,wide_res,v,w,state,elapsed,age,count,outputs,wall,pose=None):
        now=time.monotonic()
        if now-self.debug_at<.2:return
        self.debug_at=now
        # Pose is only used for optional display, never passed into steering.
        if pose is not None:
            x,y,stamp=pose
            if self.previous_pose is not None:
                px,py,ts=self.previous_pose
                if stamp>ts:self.actual_speed=math.hypot(x-px,y-py)/((stamp-ts)/1e9)
            self.previous_pose=pose
        with self.lock:
            self.debug_slot=(scales,near_res,wide_res,v,w,state,elapsed,age,count,outputs,wall,self.read_stamp,self.actual_speed)
    def debug_loop(self):
        while not self.closed:
            with self.lock:slot=self.debug_slot;self.debug_slot=None
            if slot is None:time.sleep(.01);continue
            try:self.publish_debug(*slot)
            except Exception as e:
                self.debug_errors+=1
                if self.debug_errors==1:self.node.get_logger().error(f'debug publish: {e}')
    def publish_debug(self,scales,nr,wr,v,w,state,elapsed,age,count,outputs,wall,stamp,actual):
        for k,i,res in (('near',0,nr),('wide',1,wr)):
            pub=self.images[k]
            if pub.get_subscription_count():
                msg=encode_bgr(overlay(scales[i]['im'],scales[i]['paths']['paths'],res),Image())
                self.header(msg,stamp,'camera_ground_projection');pub.publish(msg)
        for k,mask in (('white','center'),('yellow','yellow')):
            pub=self.images[k]
            if pub.get_subscription_count():
                a=np.ascontiguousarray(scales[0]['result'][mask]);msg=Image()
                msg.height,msg.width=map(int,a.shape);msg.encoding='mono8';msg.step=msg.width;msg.data=array('B',a.tobytes())
                self.header(msg,stamp,'camera_ground_projection');pub.publish(msg)
        if self.target.get_subscription_count():
            # Exact instantaneous command arc, not a claimed future trajectory.
            msg=RosPath();self.header(msg,stamp)
            if v>0:
                k=w/v
                for s in np.linspace(0.,min(1.0,max(.3,v*.4)),21):
                    p=PoseStamped();p.header=msg.header;t=k*s
                    p.pose.position.x=float(s if abs(k)<1e-8 else math.sin(t)/k)
                    p.pose.position.y=float(0. if abs(k)<1e-8 else (1-math.cos(t))/k)
                    p.pose.orientation.z=math.sin(t/2);p.pose.orientation.w=math.cos(t/2);msg.poses.append(p)
            self.target.publish(msg)
        if self.candidates.get_subscription_count():
            msg=MarkerArray();clear=Marker();self.header(clear,stamp);clear.action=Marker.DELETEALL;msg.markers.append(clear)
            for i,scale in enumerate(scales):
                for j,p in enumerate(scale['paths']['paths']):
                    m=Marker();self.header(m,stamp);m.ns='near' if i==0 else 'wide';m.id=j
                    m.type=Marker.LINE_STRIP;m.action=Marker.ADD;m.pose.orientation.w=1.;m.scale.x=.012
                    m.color.r=.2;m.color.g=.8;m.color.b=1. if i else .3;m.color.a=1.
                    m.points=[Point(x=float(x+CAMERA_X),y=float(y),z=.02) for x,y in p['points_xy_m']]
                    m.lifetime.nanosec=400_000_000;msg.markers.append(m)
            self.candidates.publish(msg)
        if actual is not None and self.vehicle.get_subscription_count():self.vehicle.publish(Float64(data=float(actual)))
        d=DiagnosticArray();self.header(d,stamp);s=DiagnosticStatus()
        s.name='camera_control';s.hardware_id='tt02';s.message=state
        # Jazzy DiagnosticStatus.level is ROS byte, not uint8. Passing an int
        # to the C converter can abort the whole process (PyBytes_Check).
        s.level=b'\x00' if v>0 else b'\x01'
        values=dict(processed=count,moving_published=outputs,output_fps=outputs/max(wall,1e-9),processing_ms=elapsed,frame_age_ms=age/1e6,debug_errors=self.debug_errors)
        s.values=[KeyValue(key=k,value=str(val)) for k,val in values.items()];d.status=[s];self.diag.publish(d)
    def close(self):
        if rclpy.ok():
            for _ in range(3):self.stop.publish(Empty());time.sleep(.05)
        self.closed=True;self.debug_thread.join();self.executor.shutdown();self.thread.join()
        self.source_frames=self.native.source_count() if self.native is not None else 0
        if self.native is not None:self.native.close()
        self.file.close();self.node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
