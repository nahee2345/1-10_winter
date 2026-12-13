"""C ABI for native ROS 2 image subscription, retaining Python GPU pipeline."""
import ctypes as C

class NativeImage:
    def __init__(self,root,intra=False):
        self.lib=C.CDLL(str(root/'ros76_image_rx.so'))
        self.lib.ros76_rx_open.argtypes=[C.c_int];self.lib.ros76_rx_open.restype=C.c_void_p
        self.lib.ros76_rx_ready.argtypes=[C.c_void_p];self.lib.ros76_rx_ready.restype=C.c_int
        self.lib.ros76_rx_read.argtypes=[C.c_void_p,C.c_void_p,C.POINTER(C.c_int64),C.c_int64]
        self.lib.ros76_rx_read.restype=C.c_int
        self.lib.ros76_rx_close.argtypes=[C.c_void_p];self.lib.ros76_rx_close.restype=None
        self.lib.ros76_rx_source_count.argtypes=[C.c_void_p];self.lib.ros76_rx_source_count.restype=C.c_int64
        self.handle=self.lib.ros76_rx_open(int(intra))
        if not self.handle:raise RuntimeError('native ROS image receiver startup failed')
    def ready(self):return bool(self.lib.ros76_rx_ready(self.handle))
    def read(self,dst,info,last):return self.lib.ros76_rx_read(self.handle,dst,info,last)
    def source_count(self):return self.lib.ros76_rx_source_count(self.handle) if self.handle else 0
    def close(self):
        if self.handle:self.lib.ros76_rx_close(self.handle);self.handle=None
