"""GPU stripe walking with original CPU label IDs, anchors and output formatting."""
import cv2
import numpy as np
from cuda_tracker_kernel import KERNEL

def prepare(mask,valid,resolution,seed_band):
    if mask.shape!=valid.shape or mask.ndim!=2 or min(mask.shape)<=0 or resolution<=0:
        raise ValueError('invalid mask geometry')
    binary=((mask>0)&(valid==255)).astype(np.uint8)
    h,w=binary.shape
    n,labels,stats,_=cv2.connectedComponentsWithStats(binary,connectivity=8)
    seen=valid==255
    nearest=np.max(np.where(seen,np.arange(h)[:,None],-1),axis=0)
    band=(np.arange(h)[:,None]>=nearest[None,:]-seed_band/resolution)&seen
    anchored=set(map(int,np.unique(labels[band&(binary>0)])))
    anchored.discard(0)
    boxes=[];anchors=[];unanchored=[]
    for i in range(1,n):
        if i not in anchored:unanchored.append(i);continue
        x,y,bw,bh,_=stats[i]
        rows,cols=np.where(labels[y:y+bh,x:x+bw]==i)
        xy=np.column_stack(((h-(rows+y)-.5)*resolution,(w/2-(cols+x)-.5)*resolution))
        p=np.median(xy[xy[:,0]<=xy[:,0].min()+.012],axis=0)
        boxes.append([i,x,y,bw,bh]);anchors.append(p)
    return labels,np.asarray(boxes,np.int32).reshape(-1,5),np.asarray(anchors,np.float64).reshape(-1,2),unanchored

def format_paths(boxes,points,counts,unanchored):
    paths=[]
    for box,arr,count in zip(boxes,points,counts):
        if not 1<=count<=251:raise RuntimeError('invalid CUDA path count')
        p=arr[:count]
        if not np.isfinite(p).all():raise RuntimeError('nonfinite CUDA path')
        if count<4:continue
        length=float(np.linalg.norm(np.diff(p,axis=0),axis=1).sum())
        if length<.10:continue
        paths.append(dict(component=int(box[0]),anchor_y_m=float(p[0,1]),length_m=length,
            points_xy_m=p.tolist(),state='ANCHORED_CANDIDATE',termination='END_OF_SUPPORT'))
    paths.sort(key=lambda q:abs(q['anchor_y_m']))
    return dict(paths=paths,unanchored_components=unanchored,
                state='CANDIDATES' if paths else 'NO_ANCHORED_PATH')

class CudaTracker:
    def __init__(self,cp):
        self.cp=cp;self.device=cp.cuda.Device().id
        self.kernel=cp.RawKernel(KERNEL,'track',options=('--fmad=false','--prec-div=true','--prec-sqrt=true'))
        self(np.ones((12,12),np.uint8),np.full((12,12),255,np.uint8),.005)
    def __call__(self,mask,valid,resolution,seed_band=.18,expected_width=.03):
        labels,boxes,anchors,unanchored=prepare(mask,valid,resolution,seed_band)
        h,w=labels.shape
        if not len(boxes):return format_paths(boxes,[],[],unanchored)
        cp=self.cp;shared=(h+w)*4
        if shared>32768:raise ValueError('unsupported tracker histogram dimensions')
        radius=max(float(np.hypot(.04*1.45,expected_width*.8+.04*.55))+1e-9,.012+1e-9)
        with cp.cuda.Device(self.device),cp.cuda.Stream(non_blocking=True):
            dlab=cp.asarray(labels);dbox=cp.asarray(boxes);danchor=cp.asarray(anchors)
            visited=cp.zeros((h,w),cp.uint8);out=cp.empty((len(boxes),251,2),cp.float64)
            counts=cp.empty(len(boxes),cp.int32)
            self.kernel((len(boxes),),(128,),(dlab,np.int32(h),np.int32(w),dbox,danchor,
                np.float64(resolution),np.float64(expected_width),np.float64(radius),visited,out,counts),
                shared_mem=shared)
            points=cp.asnumpy(out);lengths=cp.asnumpy(counts)
        return format_paths(boxes,points,lengths,unanchored)
