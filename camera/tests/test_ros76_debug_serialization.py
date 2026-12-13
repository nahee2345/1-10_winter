"""Exercise the production debug publisher using real ROS message serialization."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import numpy as np
from rclpy.serialization import serialize_message,deserialize_message
from ros76_io import RosIO
from diagnostic_msgs.msg import DiagnosticArray

class Sink:
    def __init__(self):self.last=None
    def get_subscription_count(self):return 1
    def publish(self,msg):
        self.last=deserialize_message(serialize_message(msg),type(msg))

io=RosIO.__new__(RosIO)
io.debug_errors=0
io.images={k:Sink() for k in ('near','wide','white','yellow')}
io.target=Sink();io.candidates=Sink();io.vehicle=Sink();io.diag=Sink()
a=np.zeros((32,32,3),np.uint8);mask=np.zeros((32,32),np.uint8)
scale=dict(im=a,paths=dict(paths=[]),result=dict(center=mask,yellow=mask))
for v,w,level,state in ((1.0,.1,b'\x00','TRACKING'),(0.,0.,b'\x01','CENTRAL_PATH_UNCERTAIN')):
    io.publish_debug([scale,scale],.0025,.0075,v,w,state,12.,20_000_000,60,58,1.,1_000_000_000,.8)
    d=io.diag.last
    assert isinstance(d,DiagnosticArray)
    assert d.status[0].level==level and d.status[0].message==state
    assert len(io.target.last.poses)==(21 if v>0 else 0)
    assert io.images['white'].last.encoding=='mono8'
    assert io.images['near'].last.encoding=='bgr8'
    assert io.candidates.last.markers[0].action==3
    assert io.vehicle.last.data==.8
print('ROS76 debug serialization PASS: diagnostic OK/WARN, BEV, masks, path, marker clear, speed')
