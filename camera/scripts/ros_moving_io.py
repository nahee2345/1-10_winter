"""ROS2 transport for the existing moving-camera loop, no pose feedback."""
import ctypes as C
import math,threading,time,csv
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile,ReliabilityPolicy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from geometry_msgs.msg import Vector3Stamped,PoseStamped,Point
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker,MarkerArray
from std_msgs.msg import Empty
from command_pair import AGE_NS,FRAME,WHEELBASE,MAX_SPEED,MAX_STEER,fresh
from moving_camera_control import candidates,matched_wide,CAMERA_X
from directional_tracker import overlay

class RosMovingIO:
    def __init__(self,root,world):
        rclpy.init()
        self.node=Node('stage72_camera_control',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.lock=threading.Lock();self.msg=None;self.seq=0;self.bad=0;self.stamp=0
        self.read_stamp=0;self.read_seq=0;self.last_debug=0.;self.cv=CvBridge();self.last_reason='START'
        self.drop_file=(root/'ros_input_drops.csv').open('w');self.drop_writer=csv.writer(self.drop_file)
        self.drop_writer.writerow(['sequence','stamp_ns','age_ms','reason','clock_ns'])
        images=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        commands=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE)
        self.sub=self.node.create_subscription(Image,'/camera/image_raw',self.on_image,images)
        self.speed=self.node.create_publisher(Vector3Stamped,'/control/target_speed',commands)
        self.steer=self.node.create_publisher(Vector3Stamped,'/control/steering',commands)
        self.stop=self.node.create_publisher(Empty,'/control/stop',commands)
        self.near=self.node.create_publisher(Image,'/camera/debug/near_paths',images)
        self.wide=self.node.create_publisher(Image,'/camera/debug/wide_paths',images)
        self.target=self.node.create_publisher(Path,'/planning/target_path',images)
        self.lanes=self.node.create_publisher(MarkerArray,'/camera/lane_paths',images)
        self.evidence=C.CDLL(str(root/'live_bridge.so'))
        self.evidence.bridge_open_pose_only.argtypes=[C.c_char_p,C.c_char_p];self.evidence.bridge_open_pose_only.restype=C.c_void_p
        self.evidence.bridge_close.argtypes=[C.c_void_p];self.evidence.bridge_close.restype=None
        self.pose_handle=self.evidence.bridge_open_pose_only(str(root/'poses.csv').encode(),world.encode())
        if not self.pose_handle:raise RuntimeError('pose-only evidence logger failed')
        self.executor=SingleThreadedExecutor();self.executor.add_node(self.node)
        self.thread=threading.Thread(target=self.executor.spin,daemon=True);self.thread.start()
    def on_image(self,m):
        stamp=m.header.stamp.sec*1_000_000_000+m.header.stamp.nanosec
        with self.lock:
            if stamp<=self.stamp or m.height!=1200 or m.width!=1920 or m.encoding not in ('rgb8','bgr8') or m.step!=5760 or len(m.data)!=6912000:
                self.bad+=1;return
            self.stamp=stamp;self.seq+=1;self.msg=m;self.arrival=time.monotonic_ns()
    def bridge_read(self,_handle,dst,info,last):
        with self.lock:
            if self.msg is None or self.seq<=last:return 0
            m,seq,stamp,arrival,bad=self.msg,self.seq,self.stamp,self.arrival,self.bad
        rgb=np.ascontiguousarray(self.cv.imgmsg_to_cv2(m,desired_encoding='rgb8'))
        C.memmove(dst,rgb.ctypes.data,rgb.nbytes)
        age=time.monotonic_ns()-arrival
        # Keep wall age and simulator clock age distinct; check both at command publication.
        info[0],info[1],info[2],info[3]=seq,stamp,age,bad
        self.read_seq=seq;self.read_stamp=stamp
        return 1
    def record_drop(self,seq,stamp,age,reason):
        self.drop_writer.writerow([seq,stamp,age/1e6,reason,self.node.get_clock().now().nanoseconds]);self.drop_file.flush()
    def header(self,msg,frame=FRAME):
        msg.header.frame_id=frame;msg.header.stamp.sec=self.read_stamp//1_000_000_000;msg.header.stamp.nanosec=self.read_stamp%1_000_000_000
    def bridge_command(self,_handle,v,w,seq,age):
        if seq==0:
            self.last_reason='STOP';self.stop.publish(Empty());return int(v==0. and w==0.)
        angle=math.atan(WHEELBASE*w/v) if v>0 else 0.
        now=self.node.get_clock().now().nanoseconds
        if seq!=self.read_seq:self.last_reason='SEQUENCE_MISMATCH'
        elif not 0<=age<=AGE_NS:self.last_reason='WALL_AGE'
        elif not fresh(self.read_stamp,now):self.last_reason='CLOCK_FUTURE' if self.read_stamp>now else 'CLOCK_STALE'
        elif not (math.isfinite(v) and math.isfinite(w) and 0<=v<=MAX_SPEED+1e-9 and abs(angle)<=MAX_STEER+1e-9 and (v>0 or w==0.)):self.last_reason='COMMAND_RANGE'
        else:self.last_reason='PUBLISHED'
        if self.last_reason!='PUBLISHED':
            self.record_drop(seq,self.read_stamp,age,self.last_reason)
            self.stop.publish(Empty());return 0
        a=Vector3Stamped();b=Vector3Stamped();self.header(a);self.header(b)
        a.vector.x=float(v);b.vector.x=float(angle)
        self.speed.publish(a);self.steer.publish(b)
        return 1 # publication only; guard acceptance is independently logged
    def debug(self,scales,paths,wide_paths,near_res,wide_res,valid):
        now=time.monotonic()
        if now-self.last_debug<.2:return
        self.last_debug=now
        for pub,scale,res in ((self.near,scales[0],near_res),(self.wide,scales[1],wide_res)):
            if pub.get_subscription_count():
                msg=self.cv.cv2_to_imgmsg(overlay(scale['im'],scale['paths']['paths'],res),encoding='bgr8')
                self.header(msg,'camera_ground_projection');pub.publish(msg)
        if not (self.target.get_subscription_count() or self.lanes.get_subscription_count()):return
        target=Path();self.header(target)
        pool=[a for a in candidates(paths) if abs(a[0,1])<=.20] if valid else []
        if len(pool)==1:
            # Same near stripe selected by Stage60/71, not an invented trajectory.
            for x,y in pool[0]:
                p=PoseStamped();p.header=target.header;p.pose.position.x=float(x+CAMERA_X);p.pose.position.y=float(y)
                p.pose.orientation.w=1.;target.poses.append(p)
        if self.target.get_subscription_count():self.target.publish(target)
        if not self.lanes.get_subscription_count():return
        markers=MarkerArray();clear=Marker();self.header(clear);clear.action=Marker.DELETEALL;markers.markers.append(clear)
        if valid:
            for i,a in enumerate(candidates(paths)+candidates(wide_paths)):
                m=Marker();self.header(m);m.ns='observed_stripes';m.id=i;m.type=Marker.LINE_STRIP;m.action=Marker.ADD
                m.pose.orientation.w=1.;m.scale.x=.012;m.color.r=.3;m.color.g=.8;m.color.b=1.;m.color.a=1.
                m.points=[Point(x=float(x+CAMERA_X),y=float(y),z=.02) for x,y in a];m.lifetime.sec=0;m.lifetime.nanosec=400_000_000
                markers.markers.append(m)
        self.lanes.publish(markers)
    def bridge_close(self,_handle):
        self.stop.publish(Empty());self.executor.shutdown();self.thread.join(timeout=2.)
        self.evidence.bridge_close(self.pose_handle);self.drop_file.close();self.node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
