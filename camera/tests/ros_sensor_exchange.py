"""Actual ROS transport of controlled camera and LiDAR contract messages, not sensor fusion."""
import json,sys,time,subprocess
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from test_sensor_exchange import camera_packets,lidar_packets
def run(root):
    root.mkdir(parents=True,exist_ok=True)
    log=(root/'exchange.log').open('w')
    proc=subprocess.Popen([sys.executable,str(Path(__file__).resolve().parents[1]/'scripts/camera_exchange_node.py')],stdout=log,stderr=subprocess.STDOUT)
    rclpy.init();n=Node('exchange_test')
    topics={'status':'camera/status','graph':'camera/debug/local_lane_graph','geometry':'camera/debug/maneuver_geometry','tracks':'lidar/tracked_objects','lidar_status':'lidar/status'}
    pubs={k:n.create_publisher(String,t,qos_profile_sensor_data) for k,t in topics.items()}
    received={k:[] for k in ('local_map','lane_paths','road_boundaries','lidar_pair_status')}
    for k in received:n.create_subscription(String,'camera/'+k,lambda m,key=k:received[key].append(json.loads(m.data)),qos_profile_sensor_data)
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.01)
    def send(k,v):
        msg=String();msg.data=json.dumps(v);pubs[k].publish(msg)
    checks={}
    try:
        end=time.monotonic()+10
        while time.monotonic()<end and (not received['local_map'] or any(p.get_subscription_count()==0 for p in pubs.values())):spin(.1)
        checks['discovery']=bool(received['local_map']) and all(p.get_subscription_count()>0 for p in pubs.values())
        stamp=n.get_clock().now().nanoseconds
        for k,v in camera_packets(stamp).items():send(k,v)
        spin(.03)
        lp=lidar_packets(stamp-20_000_000);send('tracks',lp['tracks']);send('lidar_status',lp['status']);spin(.06)
        checks['camera_paths']=any(x['stamp_ns']==stamp and len(x['lane_paths'])==1 for x in received['lane_paths'])
        checks['camera_boundaries']=any(x['stamp_ns']==stamp and len(x['road_boundaries'])==1 for x in received['road_boundaries'])
        checks['pair']=any(x['state']=='TIME_FRAME_COMPATIBLE' and x['camera_stamp_ns']==stamp and x['free_space']=='UNKNOWN' for x in received['lidar_pair_status'])
        spin(.22)
        checks['expiry']=bool(received['local_map']) and received['local_map'][-1]['state']!='OBSERVATIONS_ONLY' and received['lidar_pair_status'][-1]['state']!='TIME_FRAME_COMPATIBLE'
        checks['no_authority']=all(x['maneuver_permission']=='NOT_EVALUATED' and x['free_space']=='UNKNOWN' for values in received.values() for x in values)
    finally:
        (root/'report.json').write_text(json.dumps(dict(checks=checks,received=received),indent=2))
        print(json.dumps(checks,indent=2),flush=True)
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        proc.terminate()
        try:proc.wait(timeout=5)
        except subprocess.TimeoutExpired:proc.kill();proc.wait()
        log.close()
    return len(checks)==6 and all(checks.values())
if __name__=='__main__':raise SystemExit(0 if run(Path(sys.argv[1])) else 1)
