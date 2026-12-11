"""Dedicated ROS image receiver; do not throttle spin with a sleep per frame."""
import csv,json,time,sys
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from camera_fps_metrics import summarize
p=Path('results/ros_bridge')
p.mkdir(parents=True,exist_ok=True)
rclpy.init()
node=rclpy.create_node('tt02_camera_fps_test')
rows=[]
def receive(m):
    rows.append(dict(stamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec,
        arrival_ns=time.monotonic_ns(),width=m.width,height=m.height,encoding=m.encoding,
        data_bytes=len(m.data),frame_id=m.header.frame_id,
        valid=(m.width==640 and m.height==360 and m.encoding in ('rgb8','bgr8')
            and m.step==1920 and len(m.data)==691200 and bool(m.header.frame_id))))
sub=node.create_subscription(Image,'/hardware/camera/image',receive,qos_profile_sensor_data)
pub=node.create_publisher(Twist,'/hardware/cmd_vel',10)
def publish(v,w):
    m=Twist();m.linear.x=v;m.angular.z=w;pub.publish(m)
def measure(name,v,w):
    rows.clear()
    # Warm up subscriber and scene under the same command; exclude warmup only.
    end=time.monotonic()+3
    next_cmd=0.
    while time.monotonic()<end:
        if time.monotonic()>=next_cmd:publish(v,w);next_cmd=time.monotonic()+.1
        rclpy.spin_once(node,timeout_sec=.01)
    rows.clear()
    end=time.monotonic()+75
    while time.monotonic()<end:
        if time.monotonic()>=next_cmd:publish(v,w);next_cmd=time.monotonic()+.1
        rclpy.spin_once(node,timeout_sec=.01)
        if len(rows)>1 and rows[-1]['stamp_ns']-rows[0]['stamp_ns']>=10_000_000_000:break
    fields=['stamp_ns','arrival_ns','width','height','encoding','data_bytes','frame_id','valid']
    with (p/f'camera_fps_{name}.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader();writer.writerows(rows)
    result=summarize(rows)
    result['command_mps']=v;result['command_yaw_rad_s']=w
    result['frame_ids']=sorted({r['frame_id'] for r in rows})
    return result
reports={}
try:
    for name,v,w in [('stationary',0.,0.),('moving',.3,.3)]:
        reports[name]=measure(name,v,w)
finally:
    for _ in range(10):
        publish(0.,0.);rclpy.spin_once(node,timeout_sec=.01)
    (p/'camera_fps_report.json').write_text(json.dumps(reports,indent=2))
    print(json.dumps(reports,indent=2),flush=True)
    node.destroy_node();rclpy.shutdown()
assert len(reports)==2 and all(r['connection_status']=='PASS' for r in reports.values()),reports
assert all(r['sim_60fps_status']=='PASS' and r['wall_60fps_status']=='PASS' for r in reports.values()), '60 FPS target not demonstrated; inspect separate simulation and wall results'
