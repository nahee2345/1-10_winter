"""Independent ROS2 adapter. Sole publisher of simulator Twist."""
import argparse,csv,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile,ReliabilityPolicy
from geometry_msgs.msg import Vector3Stamped,Twist
from std_msgs.msg import Empty
from command_pair import PairGate

def stamp_ns(msg):return msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec

class DriveGuard(Node):
    def __init__(self,log=None,sim=True,max_speed=11./3.6):
        super().__init__('stage76_drive_guard',parameter_overrides=[Parameter('use_sim_time',value=sim)])
        self.gate=PairGate(max_speed);self.file=Path(log).open('w') if log else None
        self.writer=csv.writer(self.file) if self.file else None
        if self.writer:self.writer.writerow(['wall_ns','stamp_ns','event','speed_mps','yaw_rate_rad_s'])
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE)
        self.pub=self.create_publisher(Twist,'/hardware/cmd_vel',qos)
        self.speed_sub=self.create_subscription(Vector3Stamped,'/control/target_speed',lambda m:self.receive('speed',m),qos)
        self.steer_sub=self.create_subscription(Vector3Stamped,'/control/steering',lambda m:self.receive('steering',m),qos)
        self.stop_sub=self.create_subscription(Empty,'/control/stop',self.stop,qos)
        self.steady=Clock(clock_type=ClockType.STEADY_TIME)
        self.timer=self.create_timer(.02,self.tick,clock=self.steady)
    def send(self,pair,reason,stamp=0):
        m=Twist();m.linear.x=float(pair[0]);m.angular.z=float(pair[1]);self.pub.publish(m)
        if self.writer:
            self.writer.writerow([time.monotonic_ns(),stamp,reason,*pair]);self.file.flush()
    def receive(self,kind,m):
        stamp=stamp_ns(m)
        value=m.vector.x if m.vector.y==0. and m.vector.z==0. else float('nan')
        pair,reason=self.gate.receive(kind,stamp,m.header.frame_id,value,time.monotonic_ns(),self.get_clock().now().nanoseconds)
        if pair is not None:self.send(pair,reason,stamp)
        elif self.writer and reason!='WAIT_PAIR':
            self.writer.writerow([time.monotonic_ns(),stamp,reason,0.,0.]);self.file.flush()
    def stop(self,_msg=None):
        self.gate.stop(self.get_clock().now().nanoseconds);self.send((0.,0.),'STOP')
    def tick(self):
        if not self.gate.tick(time.monotonic_ns(),self.get_clock().now().nanoseconds):self.send((0.,0.),'WATCHDOG')
    def close(self):
        self.stop()
        if self.file:self.file.close()

def main():
    p=argparse.ArgumentParser();p.add_argument('--log',type=Path);p.add_argument('--speed-kmh',type=float,default=15.);a=p.parse_args()
    rclpy.init();n=DriveGuard(a.log,max_speed=a.speed_kmh/3.6)
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:
        if rclpy.ok():n.close()
        elif n.file:n.file.close()
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
