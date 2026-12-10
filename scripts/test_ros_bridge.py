import math,time,json
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,LaserScan,JointState
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import Twist
rclpy.init()
node=rclpy.create_node('hardware_bridge_test')
data={}
counts={}
subs=[]
for key,typ,topic in [('image',Image,'/hardware/camera/image'),('scan',LaserScan,'/hardware/scan'),('odom',Odometry,'/hardware/wheel_odometry'),('clock',Clock,'/clock'),('encoders',JointState,'/hardware/encoders'),('tf',TFMessage,'/tf')]:
    def receive(msg,k=key):
        data[k]=msg
        counts[k]=counts.get(k,0)+1
    subs.append(node.create_subscription(typ,topic,receive,qos_profile_sensor_data))
pub=node.create_publisher(Twist,'/hardware/cmd_vel',10)
p=Path('results/ros_bridge')
report={}
def spin_until(predicate,seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.1)
        if predicate(): return True
    return False
def xy():
    q=data['odom'].pose.pose.position
    return q.x,q.y
try:
    assert spin_until(lambda:len(data)==6 and pub.get_subscription_count()>0,90), f'missing topics: {list(data)}'
    im=data['image']; scan=data['scan']
    report.update(width=im.width,height=im.height,image_bytes=len(im.data),scan_samples=len(scan.ranges))
    assert (im.width,im.height)==(640,360)
    assert len(im.data)==im.step*im.height
    assert len(scan.ranges)==720
    assert math.isfinite(scan.angle_increment) and scan.angle_increment>0
    assert abs(scan.range_min-.05)<.001 and abs(scan.range_max-12)<.001
    assert all(not math.isnan(v) and (math.isinf(v) or scan.range_min<=v<=scan.range_max) for v in scan.ranges)
    assert im.encoding in ('rgb8','bgr8'), im.encoding
    report['sensor_frame_ids']={'camera':im.header.frame_id,'lidar':scan.header.frame_id}
    assert all(report['sensor_frame_ids'].values())
    enc=data['encoders']
    assert len(enc.name)==4 and len(enc.position)==4, list(enc.name)
    assert len(data['tf'].transforms)>0
    initial=dict(zip(enc.name,enc.position))
    start=xy(); cmd=Twist();cmd.linear.x=.2;cmd.angular.z=.1
    end=time.monotonic()+12
    while time.monotonic()<end:
        pub.publish(cmd)
        rclpy.spin_once(node,timeout_sec=.1)
        time.sleep(.05)
    enc=data['encoders']
    report['encoder_delta_rad']={n:v-initial[n] for n,v in zip(enc.name,enc.position)}
    assert all(abs(v)>.1 for v in report['encoder_delta_rad'].values())
    report['odometry_displacement_m']=math.dist(start,xy())
    assert report['odometry_displacement_m']>.05
    before=data['clock'].clock.sec*10**9+data['clock'].clock.nanosec
    assert spin_until(lambda:data['clock'].clock.sec*10**9+data['clock'].clock.nanosec>before,10)
    report['status']='PASS'
finally:
    for _ in range(10):
        pub.publish(Twist())
        rclpy.spin_once(node,timeout_sec=.1)
    report['message_counts']=counts
    report.setdefault('status','FAIL')
    (p/'typed_report.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))
    node.destroy_node()
    rclpy.shutdown()
