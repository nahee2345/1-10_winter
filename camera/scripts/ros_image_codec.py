"""RGB8/BGR8 ROS Image conversion without cv_bridge or NumPy C-extension ABI."""
from array import array
import numpy as np

def decode_rgb(msg):
    h,w=int(msg.height),int(msg.width)
    if h<=0 or w<=0 or msg.encoding not in ('rgb8','bgr8') or msg.step!=3*w or len(msg.data)!=h*msg.step:
        raise ValueError('invalid packed RGB8/BGR8 image')
    # ROS generated Image.data is an array('B'); keep its owner alive through the view.
    image=np.frombuffer(msg.data,dtype=np.uint8).reshape(h,w,3)
    if msg.encoding=='bgr8':image=image[:,:,::-1]
    return np.ascontiguousarray(image)

def encode_bgr(image,msg):
    if image.dtype!=np.uint8 or image.ndim!=3 or image.shape[2]!=3 or min(image.shape[:2])<=0:
        raise ValueError('expected uint8 HxWx3 BGR image')
    msg.height,msg.width=map(int,image.shape[:2])
    msg.encoding='bgr8';msg.is_bigendian=0;msg.step=3*msg.width
    msg.data=array('B',np.ascontiguousarray(image).tobytes())
    return msg
