"""Pixel-exact transport tests; optional real ROS message type."""
from array import array
from pathlib import Path
from types import SimpleNamespace
import sys
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from ros_image_codec import decode_rgb,encode_bgr

def run(factory):
    rng=np.random.default_rng(72)
    for h,w in ((2,3),(1200,1920)):
        bgr=rng.integers(0,256,(h,w,3),dtype=np.uint8)
        for src in (bgr,bgr[:,::-1]):
            m=encode_bgr(src,factory())
            assert m.height==h and m.width==w and m.step==3*w and m.encoding=='bgr8'
            assert len(m.data)==h*w*3
            assert np.array_equal(decode_rgb(m),src[:,:,::-1])
            assert decode_rgb(m).flags.c_contiguous
            m.encoding='rgb8'
            assert np.array_equal(decode_rgb(m),src)
            m.step+=1
            try:decode_rgb(m)
            except ValueError:pass
            else:raise AssertionError('invalid step accepted')
    print('RGB/BGR pixel parity, full resolution, noncontiguous input and invalid layout PASS',np.__version__,factory.__name__)

if __name__=='__main__':
    if '--ros' in sys.argv:
        from sensor_msgs.msg import Image
        run(Image)
    else:run(SimpleNamespace)
