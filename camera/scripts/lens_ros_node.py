#!/usr/bin/env python3
"""Bridge ideal Gazebo frames into a synthetic raw camera stream and rectify it."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
from lens_pipeline import Lens

class LensNode(Node):
    def __init__(self):
        super().__init__("camera_lens_sim")
        profile=self.declare_parameter("profile","nominal").value
        estimate=self.declare_parameter("estimated_calibration","").value
        self.lens=Lens(profile,estimate or None)
        self.bridge=CvBridge()
        q=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,history=HistoryPolicy.KEEP_LAST)
        self.raw=self.create_publisher(Image,"camera/image_raw",q)
        self.rect=self.create_publisher(Image,"camera/image_rect",q)
        self.mask=self.create_publisher(Image,"camera/rect_valid_mask",q)
        self.info=self.create_publisher(CameraInfo,"camera/camera_info",q)
        self.sub=self.create_subscription(Image,"camera/sim_ideal",self.on_frame,q)
    def on_frame(self,msg):
        try:
            frame=self.bridge.imgmsg_to_cv2(msg,desired_encoding="bgr8")
            raw=self.lens.inject(frame)
            rect=self.lens.rectify(raw)
            for pub,im,enc in [(self.raw,raw,"bgr8"),(self.rect,rect,"bgr8"),(self.mask,self.lens.rect_valid,"mono8")]:
                m=self.bridge.cv2_to_imgmsg(im,encoding=enc);m.header=msg.header;pub.publish(m)
            c=CameraInfo();c.header=msg.header;c.width,c.height=self.lens.size
            c.distortion_model="plumb_bob";c.d=self.lens.D.tolist()
            c.k=self.lens.K.flatten().tolist();c.r=[1.,0.,0.,0.,1.,0.,0.,0.,1.]
            k=self.lens.K;c.p=[k[0,0],0.,k[0,2],0.,0.,k[1,1],k[1,2],0.,0.,0.,1.,0.]
            self.info.publish(c)
        except (ValueError,RuntimeError) as e:
            self.get_logger().error(str(e))
def main():
    rclpy.init()
    node=LensNode()
    try:rclpy.spin(node)
    finally:node.destroy_node();rclpy.shutdown()
if __name__=="__main__":main()
