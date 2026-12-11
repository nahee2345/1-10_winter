#!/usr/bin/env python3
"""Camera-only interface adapter; provisional JSON topics, no actuator outputs."""
import json,time
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from sensor_exchange import ConsumerGuard,LidarInbox,export_camera

class Exchange(Node):
    def __init__(self):
        super().__init__('camera_sensor_exchange')
        self.guard=ConsumerGuard();self.lidar=LidarInbox()
        self.pubs={k:self.create_publisher(String,'camera/'+k,qos_profile_sensor_data) for k in ('local_map','lane_paths','road_boundaries','lidar_pair_status')}
        for kind,topic in (('status','camera/status'),('graph','camera/debug/local_lane_graph'),('geometry','camera/debug/maneuver_geometry'),('tracks','lidar/tracked_objects'),('lidar_status','lidar/status')):
            self.create_subscription(String,topic,lambda m,k=kind:self.receive(k,m),qos_profile_sensor_data)
        self.steady=Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.02,self.publish_all,clock=self.steady)
    def times(self):return self.get_clock().now().nanoseconds,time.monotonic_ns()
    def receive(self,k,m):
        try:p=json.loads(m.data)
        except (TypeError,ValueError):p=None
        now,wall=self.times()
        if k in ('tracks','lidar_status'):self.lidar.ingest('tracks' if k=='tracks' else 'status',p,now,wall)
        else:self.guard.ingest(k,p,now,wall)
        self.publish_all()
    def publish_all(self):
        now,wall=self.times();camera=export_camera(self.guard,now,wall)
        data={'local_map':camera,'lidar_pair_status':self.lidar.pair(camera,now,wall)}
        for k in ('lane_paths','road_boundaries'):
            data[k]={**{key:v for key,v in camera.items() if key not in ('lane_paths','road_boundaries','adjacency_candidates','junction_candidates')},k:camera[k]}
        for k,p in data.items():
            m=String();m.data=json.dumps(p,allow_nan=False);self.pubs[k].publish(m)
def main():
    rclpy.init();n=Exchange()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
