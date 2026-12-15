"""Compact native tracker: retain exact OpenCV component IDs and seed semantics."""
import ctypes as C
import subprocess,tempfile
from pathlib import Path
import cv2
import numpy as np
from cuda_tracker import format_paths

def prepare_compact(mask,valid,resolution,seed_band):
    if mask.shape!=valid.shape or mask.ndim!=2 or min(mask.shape)<=0 or resolution<=0:
        raise ValueError('invalid mask geometry')
    seen=valid==255
    binary=((mask>0)&seen).astype(np.uint8)
    h,w=binary.shape
    n,labels,stats,_=cv2.connectedComponentsWithStats(binary,connectivity=8)
    # Boolean reverse scan avoids constructing an HxW int64 array.
    nearest=h-1-np.argmax(seen[::-1],axis=0)
    nearest[~seen.any(axis=0)]=-1
    band=(np.arange(h)[:,None]>=nearest[None,:]-seed_band/resolution)&seen
    anchored=set(map(int,np.unique(labels[band&(binary>0)])))
    anchored.discard(0)
    boxes=[];anchors=[];unanchored=[]
    for i in range(1,n):
        if i not in anchored:unanchored.append(i);continue
        x,y,bw,bh,_=stats[i]
        # Only points within the original 12 mm seed slice need coordinates.
        bottom=int(y+bh-1)
        start=(h-bottom-.5)*resolution
        row_numbers=np.arange(y,bottom+1)
        seed_rows=row_numbers[(h-row_numbers-.5)*resolution<=start+.012]
        first=int(seed_rows[0])
        rows,cols=np.where(labels[first:bottom+1,x:x+bw]==i)
        xy=np.column_stack(((h-(rows+first)-.5)*resolution,(w/2-(cols+x)-.5)*resolution))
        boxes.append([i,x,y,bw,bh]);anchors.append(np.median(xy,axis=0))
    return labels,np.asarray(boxes,np.int32).reshape(-1,5),np.asarray(anchors,np.float64).reshape(-1,2),unanchored

class CompactNativeTracker:
    def __init__(self):
        self.temp=tempfile.TemporaryDirectory(prefix='camera-compact-tracker-')
        src=Path(__file__).with_name('compact_tracker.cc');lib=Path(self.temp.name)/'tracker.so'
        subprocess.run(['g++','-std=c++17','-O3','-shared','-fPIC','-ffp-contract=off','-fno-fast-math',str(src),'-o',str(lib)],check=True)
        self.lib=C.CDLL(str(lib));self.walk=self.lib.walk_compact
        d=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
        i=np.ctypeslib.ndpointer(dtype=np.int32,flags='C_CONTIGUOUS')
        self.walk.argtypes=[i]+[C.c_int]*7+[C.c_double]*5+[d]
        self.walk.restype=C.c_int
    def __call__(self,mask,valid,resolution,seed_band=.18,expected_width=.03):
        labels,boxes,anchors,unanchored=prepare_compact(mask,valid,resolution,seed_band)
        h,w=labels.shape
        radius=max(float(np.hypot(.04*1.45,expected_width*.8+.04*.55))+1e-9,.012+1e-9)
        points=np.empty((len(boxes),251,2),np.float64);counts=np.empty(len(boxes),np.int32)
        for k,(box,p) in enumerate(zip(boxes,anchors)):
            counts[k]=self.walk(labels,h,w,*map(int,box),resolution,expected_width,radius,float(p[0]),float(p[1]),points[k])
            if not 1<=counts[k]<=251:raise RuntimeError('compact tracker failed')
        return format_paths(boxes,points,counts,unanchored)
