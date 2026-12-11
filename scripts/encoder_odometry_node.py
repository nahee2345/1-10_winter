import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from wheel_odometry import WheelOdometry
class EncoderOdometry(Node):
    def __init__(self):
        super().__init__('tt02_encoder_odometry')
        self.model=WheelOdometry()
        self.pub=self.create_publisher(Odometry,'/hardware/wheel_odometry',10)
        self.tf=TransformBroadcaster(self)
        self.sub=self.create_subscription(JointState,'/hardware/encoders',self.receive,qos_profile_sensor_data)
    def receive(self,m):
        pos={n.split('::')[-1]:p for n,p in zip(m.name,m.position)}
        if not {'rear_left_spin','rear_right_spin'}<=pos.keys():return
        stamp=m.header.stamp
        v=self.model.step(stamp.sec+stamp.nanosec*1e-9,pos['rear_left_spin'],pos['rear_right_spin'])
        if v is None:return
        x,y,yaw,vx,w=v
        o=Odometry();o.header.stamp=stamp;o.header.frame_id='odom';o.child_frame_id='base_link'
        o.pose.pose.position.x=x;o.pose.pose.position.y=y
        o.pose.pose.orientation.z=math.sin(yaw/2);o.pose.pose.orientation.w=math.cos(yaw/2)
        o.twist.twist.linear.x=vx;o.twist.twist.angular.z=w
        for i in range(6):
            o.pose.covariance[i*7]=(.05,.05,1e3,1e3,1e3,.2)[i]
            o.twist.covariance[i*7]=(.05,.1,1e3,1e3,1e3,.2)[i]
        self.pub.publish(o)
        t=TransformStamped();t.header=o.header;t.child_frame_id=o.child_frame_id
        t.transform.translation.x=x;t.transform.translation.y=y;t.transform.rotation=o.pose.pose.orientation
        self.tf.sendTransform(t)
def main():
    rclpy.init();n=EncoderOdometry()
    try:rclpy.spin(n)
    finally:n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
