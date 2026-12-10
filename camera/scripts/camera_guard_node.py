#!/usr/bin/env python3
"""Independent ROS process; validity metadata only, never drive commands."""
import json,time
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String
from consumer_guard import ConsumerGuard

class GuardNode(Node):
    def __init__(self):
        super().__init__('camera_consumer_guard')
        self.guard=ConsumerGuard()
        self.pub=self.create_publisher(String,'camera/guard_status',qos_profile_sensor_data)
        for kind,topic in (('status','camera/status'),('graph','camera/debug/local_lane_graph'),('geometry','camera/debug/maneuver_geometry')):
            self.create_subscription(String,topic,lambda msg,k=kind:self.receive(k,msg),qos_profile_sensor_data)
        self.steady=Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.02,self.publish,clock=self.steady)
    def times(self):return self.get_clock().now().nanoseconds,time.monotonic_ns()
    def receive(self,kind,msg):
        try:payload=json.loads(msg.data)
        except (ValueError,TypeError):payload=None
        self.guard.ingest(kind,payload,*self.times())
        self.publish()
    def publish(self):
        result=String();result.data=json.dumps(self.guard.report(*self.times()),allow_nan=False)
        self.pub.publish(result)
def main():
    rclpy.init();n=GuardNode()
    try:rclpy.spin(n)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
