"""Actual DDS messages and independent guard process. Fault-injection only."""
import json,sys,time,subprocess
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from test_consumer_guard import packets

def run(root):
    root.mkdir(parents=True,exist_ok=True)
    log=(root/'guard.log').open('w')
    proc=subprocess.Popen([sys.executable,str(Path(__file__).resolve().parents[1]/'scripts/camera_guard_node.py')],stdout=log,stderr=subprocess.STDOUT)
    rclpy.init();n=Node('camera_guard_injection')
    topics={'status':'camera/status','graph':'camera/debug/local_lane_graph','geometry':'camera/debug/maneuver_geometry'}
    pubs={k:n.create_publisher(String,t,qos_profile_sensor_data) for k,t in topics.items()}
    received=[]
    n.create_subscription(String,'camera/guard_status',lambda m:received.append(dict(wall=time.monotonic(),**json.loads(m.data))),qos_profile_sensor_data)
    checks={}
    def spin(sec):
        end=time.monotonic()+sec
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.01)
    def send(p):
        for k,v in p.items():
            m=String();m.data=json.dumps(v);pubs[k].publish(m)
    def fresh():
        stamp=n.get_clock().now().nanoseconds
        send(packets(stamp));spin(.06)
        return stamp
    try:
        end=time.monotonic()+10
        while time.monotonic()<end and (not received or any(p.get_subscription_count()==0 for p in pubs.values())):spin(.1)
        checks['discovery']=bool(received) and all(p.get_subscription_count()>0 for p in pubs.values())
        stamp=fresh()
        checks['matched']=any(x['valid'] and x['stamp_ns']==stamp for x in received)
        # Publisher remains alive but repeats an old stamp; cannot extend TTL.
        start=time.monotonic();send({'status':packets(stamp)['status']});spin(.23)
        checks['expiry']=bool(received) and not received[-1]['valid'] and any(x['wall']>=start and not x['valid'] for x in received)
        stamp=fresh();checks['recovery']=any(x['valid'] and x['stamp_ns']==stamp for x in received)
        send({'status':{'state':'PROCESSING_TIMEOUT'}});spin(.06)
        checks['explicit_fault']=not received[-1]['valid']
        stamp=fresh();checks['before_silence']=any(x['valid'] and x['stamp_ns']==stamp for x in received)
        # Remove producer publishers; guard continues publishing invalid status.
        for p in pubs.values():n.destroy_publisher(p)
        spin(.30);checks['producer_disappears']=not received[-1]['valid'] and proc.poll() is None
    finally:
        (root/'observations.json').write_text(json.dumps(received,indent=2))
        (root/'checks.json').write_text(json.dumps(checks,indent=2))
        print(json.dumps(checks,indent=2),flush=True)
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        proc.terminate()
        try:proc.wait(timeout=5)
        except subprocess.TimeoutExpired:proc.kill();proc.wait()
        log.close()
    return all(checks.values()) and len(checks)==7
if __name__=='__main__':raise SystemExit(0 if run(Path(sys.argv[1])) else 1)
