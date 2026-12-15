"""Real ROS TF transport and production snapshot; controlled inputs, not vehicle motion."""
import json,sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Header,String
from sensor_msgs.msg import Image
from camera_fixture_node import CameraFixture
from attitude_geometry import fixture_optical

def make(parent,child,stamp,R,t):
    m=TransformStamped();m.header.frame_id=parent;m.child_frame_id=child
    m.header.stamp=Time(nanoseconds=stamp).to_msg()
    q=Rotation.from_matrix(R).as_quat()
    m.transform.rotation.x,m.transform.rotation.y,m.transform.rotation.z,m.transform.rotation.w=map(float,q)
    m.transform.translation.x,m.transform.translation.y,m.transform.translation.z=map(float,t)
    return m
def header(stamp,frame='camera_optical_frame'):
    h=Header();h.stamp=Time(nanoseconds=stamp).to_msg();h.frame_id=frame;return h
def run(root):
    root.mkdir(parents=True,exist_ok=True)
    rclpy.init(args=['--ros-args','-p','pose_mode:=odom_tf','-p','debug_images:=false','-p','debug_details:=false'])
    cam=CameraFixture();src=Node('camera_tf_injection',use_global_arguments=False)
    br=TransformBroadcaster(src)
    pub=src.create_publisher(Image,'camera/sim_ideal',qos_profile_sensor_data)
    pose_messages=[];graphs=[]
    src.create_subscription(String,'camera/debug/pose_status',lambda m:pose_messages.append(json.loads(m.data)),qos_profile_sensor_data)
    src.create_subscription(String,'camera/debug/local_lane_graph',lambda m:graphs.append(json.loads(m.data)),qos_profile_sensor_data)
    ex=SingleThreadedExecutor();ex.add_node(src);ex.add_node(cam)
    checks={};errors=[]
    def spin(sec):
        until=time.monotonic()+sec
        while time.monotonic()<until:ex.spin_once(timeout_sec=.01)
    def send(stamp,x,y,yaw,roll,pitch,level=True,center=(0,0,.28)):
        R0,_=fixture_optical(.28,pitch)
        R=R0@Rotation.from_euler('x',roll,degrees=True).as_matrix()
        t=-R@np.asarray(center)
        world=Rotation.from_euler('z' if level else 'zx',yaw if level else [yaw,.1]).as_matrix()
        # TF parent<-child: ground<-optical is inverse of projection transform.
        br.sendTransform([make('odom',cam.ground_frame,stamp,world,[x,y,0]),
                          make(cam.ground_frame,cam.optical_frame,stamp,R.T,-R.T@t)])
        return R,t
    def reject(stamp,frame='camera_optical_frame'):
        try:cam.snapshot(header(stamp,frame),stamp)
        except Exception:return True
        return False
    try:
        spin(1.)
        base=src.get_clock().now().nanoseconds-2_000_000_000
        checks['missing_tf']=reject(base)
        transforms=[]
        for i,(roll,pitch) in enumerate([(-8,27),(0,35),(8,43)]):
            stamp=base+i*100_000_000
            pose=(.15*i,-.06*i,.12*i)
            R,t=send(stamp,*pose,roll,pitch)
            transforms.append((stamp,pose,R,t))
            spin(.15)
        checks['dynamic_pose']=True
        checks['metric_projection']=True
        for stamp,expected,R,t in transforms:
            pose,frame=cam.snapshot(header(stamp),stamp)
            checks['dynamic_pose'] &= frame=='odom' and bool(np.allclose(pose,expected,atol=1e-9,rtol=0))
            C=-R.T@t
            for b in (cam.near,cam.wide):
                for row,col in [(b.rows//3,b.cols//2),(b.rows//2,b.cols//2-25),(b.rows//2,b.cols//2+25)]:
                    if not b.geometric[row,col]:continue
                    ray=R.T@np.linalg.solve(cam.K,[b.mx[row,col],b.my[row,col],1.])
                    q=(C-C[2]/ray[2]*ray)[:2]
                    expected_xy=np.array([(b.rows-row-.5)*b.resolution,(b.cols/2-col-.5)*b.resolution])
                    errors.append(float(np.linalg.norm(q-expected_xy)))
        checks['metric_projection']=len(errors)>=12 and max(errors)<1e-5
        saved=cam.near;stamp=transforms[-1][0]
        cam.snapshot(header(stamp),stamp);checks['cache_same_pose']=cam.near is saved
        checks['wrong_frame']=reject(stamp,'unexpected_optical')
        checks['future_tf_missing']=reject(stamp+100_000_000)
        # Verify interpolated odometry between the first two measurements.
        mid=base+50_000_000
        pose,frame=cam.snapshot(header(mid),mid)
        checks['tf_interpolation']=frame=='odom' and bool(np.allclose(pose,[.075,-.03,.06],atol=1e-8,rtol=0))
        stamp=base+300_000_000
        send(stamp,0,0,0,0,35,level=False);spin(.15)
        checks['nonlevel_ground_rejected']=reject(stamp)
        stamp=base+400_000_000
        send(stamp,0,0,0,0,35,center=(.05,0,.28));spin(.15)
        checks['wrong_ground_origin_rejected']=reject(stamp)
        # Send a real DDS image with a fresh stamp but no corresponding TF.
        # No success deadline changes and no simulator truth used.
        end=time.monotonic()+3
        while pub.get_subscription_count()==0 and time.monotonic()<end:spin(.05)
        stamp=src.get_clock().now().nanoseconds
        msg=Image();msg.header=header(stamp);msg.width=1920;msg.height=1200
        msg.encoding='bgr8';msg.step=5760;msg.data=bytes(msg.step*msg.height)
        pub.publish(msg);spin(.35)
        checks['missing_tf_image_invalid']=any(x.get('stamp_ns')==stamp and x.get('state')=='INVALID' for x in pose_messages) and any(x.get('stamp_ns')==stamp and x.get('state')=='POSE_OR_FRAME_INVALID' and not x.get('nodes') for x in graphs)
        checks['no_valid_graph_for_missing_tf']=not any(x.get('stamp_ns')==stamp and x.get('state')=='OBSERVATION_GRAPH' for x in graphs)
    finally:
        report=dict(checks=checks,ray_plane_count=len(errors),max_error_m=max(errors,default=None),pose_messages=pose_messages,graphs=graphs)
        (root/'report.json').write_text(json.dumps(report,indent=2,allow_nan=False))
        print(json.dumps({k:v for k,v in report.items() if k not in ('pose_messages','graphs')},indent=2),flush=True)
        ex.shutdown();cam.processor.close();cam.destroy_node();src.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    return len(checks)==11 and all(checks.values())
if __name__=='__main__':raise SystemExit(0 if run(Path(sys.argv[1])) else 1)
