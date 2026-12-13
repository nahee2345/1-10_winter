"""Actual ROS DDS exchange with independent adapter and fault cases."""
import math,sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import Vector3Stamped,Twist
from std_msgs.msg import Empty
from ros_drive_guard import DriveGuard
def main():
    rclpy.init();guard=DriveGuard(sim=False);n=Node('stage72_guard_probe')
    speed=n.create_publisher(Vector3Stamped,'/control/target_speed',1)
    steer=n.create_publisher(Vector3Stamped,'/control/steering',1)
    stop=n.create_publisher(Empty,'/control/stop',1)
    got=[];sub=n.create_subscription(Twist,'/hardware/cmd_vel',lambda m:got.append((m.linear.x,m.angular.z)),10)
    ex=SingleThreadedExecutor();ex.add_node(n);ex.add_node(guard)
    def spin(sec):
        end=time.monotonic()+sec
        while time.monotonic()<end:ex.spin_once(timeout_sec=.005)
    def msg(t,v):
        m=Vector3Stamped();m.header.stamp=t;m.header.frame_id='rear_axle';m.vector.x=v;return m
    try:
        spin(2.);assert speed.get_subscription_count() and steer.get_subscription_count() and sub.get_publisher_count()
        t=n.get_clock().now().to_msg();got.clear();speed.publish(msg(t,2.));spin(.06)
        assert not any(v>0 for v,_ in got)
        steer.publish(msg(t,.1));spin(.04);assert any(v==2. and abs(w-2*math.tan(.1)/.257)<1e-9 for v,w in got)
        spin(.20);assert got[-1]==(0.,0.)
        got.clear();speed.publish(msg(t,2.));steer.publish(msg(t,.1));spin(.10);assert not any(v>0 for v,_ in got)
        t=n.get_clock().now().to_msg();speed.publish(msg(t,2.));spin(.02)
        u=n.get_clock().now().to_msg();got.clear();steer.publish(msg(u,.1));spin(.05);assert not any(v>0 for v,_ in got)
        speed.publish(msg(u,2.));spin(.03);assert any(v>0 for v,_ in got)
        stop.publish(Empty());spin(.04);assert got[-1]==(0.,0.)
        t=n.get_clock().now().to_msg();got.clear();speed.publish(msg(t,99.));steer.publish(msg(t,.1));spin(.05);assert not any(v>0 for v,_ in got)
        print('ROS2 DDS pair, mismatch, replay, explicit stop, invalid and watchdog PASS')
    finally:
        ex.shutdown();guard.close();guard.destroy_node();n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
