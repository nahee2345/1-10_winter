"""Explicit native tracker, compiled once before frame processing; no silent fallback."""
import ctypes as C
import subprocess
import tempfile
from pathlib import Path
import numpy as np
from directional_tracker import trace

class NativeTracker:
    def __init__(self,compact=False):
        self.compact=None
        if compact:
            from compact_tracker import CompactNativeTracker
            self.compact=CompactNativeTracker();return
        self.temp=tempfile.TemporaryDirectory(prefix='camera-tracker-')
        src=Path(__file__).with_name('native_tracker.cc')
        lib=Path(self.temp.name)/'tracker.so'
        subprocess.run(['g++','-std=c++17','-O3','-shared','-fPIC','-ffp-contract=off','-fno-fast-math',str(src),'-o',str(lib)],check=True)
        self.lib=C.CDLL(str(lib))
        self.walk=self.lib.walk_stripe
        d=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
        i=np.ctypeslib.ndpointer(dtype=np.int32,flags='C_CONTIGUOUS')
        self.walk.argtypes=[d,C.c_int,i,C.c_int,C.c_int,i,C.c_int,C.c_int,C.c_int,C.c_int,C.c_int,
                            C.c_double,C.c_double,C.c_double,C.c_double,C.c_double,d]
        self.walk.restype=C.c_int
    def points(self,xy,grid,labels,p,i,x0,y0,res,width,radius):
        xy=np.ascontiguousarray(xy,dtype=np.float64)
        grid=np.ascontiguousarray(grid,dtype=np.int32)
        labels=np.ascontiguousarray(labels,dtype=np.int32)
        h,w=labels.shape;bh,bw=grid.shape
        out=np.empty((251,2),np.float64)
        count=self.walk(xy,len(xy),grid,bh,bw,labels,h,w,i,x0,y0,res,width,radius,float(p[0]),float(p[1]),out)
        if not 1<=count<=251 or not np.isfinite(out[:count]).all():raise RuntimeError('native tracker failed')
        return out[:count]
    def __call__(self,mask,valid,resolution,seed_band=.18,expected_width=.03):
        if self.compact is not None:return self.compact(mask,valid,resolution,seed_band,expected_width)
        return trace(mask,valid,resolution,seed_band,expected_width,walker=self.points)
