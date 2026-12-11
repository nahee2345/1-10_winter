"""Batched exact chamfer rank selection with one device sort per bounded group."""
import numpy as np
from cuda_stream_pool import worker_stream
import cv2
from stripe_detector import thickness_pixels

BATCH=r'''
extern "C" __global__ void batch_chamfer(const unsigned char* masks,const int* meta,
    unsigned long long* keys,int n){
    int k=blockIdx.y,i=blockIdx.x*blockDim.x+threadIdx.x;
    if(k>=n)return;
    int off=meta[3*k],h=meta[3*k+1],w=meta[3*k+2];
    if(i>=h*w)return;
    const unsigned char* m=masks+off;
    float value=0;
    if(m[i]){
        int r=i/w,c=i%w;
        int best=min(min(r+1,h-r),min(c+1,w-c))*65536;
        for(int d=1;d*65536<best;d++){
            probe(m,h,w,r,c,-d,0,best);probe(m,h,w,r,c,d,0,best);
            probe(m,h,w,r,c,0,-d,best);probe(m,h,w,r,c,0,d,best);
            for(int q=-d;q<=d;q++){
                probe(m,h,w,r,c,-d,q,best);probe(m,h,w,r,c,d,q,best);
            }
            for(int q=1-d;q<d;q++){
                probe(m,h,w,r,c,q,-d,best);probe(m,h,w,r,c,q,d,best);
            }
        }
        value=(float)best*(1.f/65536.f);
    }
    keys[off+i]=((unsigned long long)k<<32)|__float_as_uint(value);
}
'''

class BatchThickness:
    def __init__(self,cp,device,base,lock,owner):
        self.cp=cp;self.device=device;self.lock=lock;self.owner=owner
        self.kernel=cp.RawKernel(base+BATCH,'batch_chamfer')
    def __call__(self,footprints,threshold):
        return self.mixed(footprints,[threshold]*len(footprints))
    def mixed(self,footprints,thresholds):
        if len(footprints)!=len(thresholds):raise ValueError('threshold count mismatch')
        if not footprints:return []
        # Bound each launch and sort's scratch memory. The same rank rule is
        # applied regardless of how many independent footprints are grouped.
        groups=[];group=[];limits=[];pixels=0
        for a,t in zip(footprints,thresholds):
            if a.ndim!=2 or min(a.shape)<=0:raise ValueError('invalid footprint')
            if group and (pixels+a.size>2_000_000 or len(group)>=256):
                groups.append((group,limits));group=[];limits=[];pixels=0
            group.append(a);limits.append(t);pixels+=a.size
        if group:groups.append((group,limits))
        result=[]
        for g,t in groups:result.extend(self.group(g,t))
        return result
    def group(self,footprints,thresholds):
        cp=self.cp;meta=[];parts=[];indices=[];fractions=[];offset=0;maxsize=0
        for a in footprints:
            a=np.ascontiguousarray(a!=0,dtype=np.uint8)
            h,w=a.shape;n=cv2.countNonZero(a)
            if not n:raise ValueError('empty footprint')
            rank=.9*(n-1);lo=int(np.floor(rank));hi=int(np.ceil(rank))
            # IEEE positive float bit ordering equals numeric ordering. All
            # background zeros precede foreground distances within each ID.
            indices.extend((offset+a.size-n+lo,offset+a.size-n+hi))
            fractions.append(rank-lo);meta.append((offset,h,w));parts.append(a.ravel())
            offset+=a.size;maxsize=max(maxsize,a.size)
        if offset>=2**31:raise ValueError('batch exceeds int32 offsets')
        with worker_stream(cp,self.device):
            packed=cp.asarray(np.concatenate(parts))
            desc=cp.asarray(np.asarray(meta,np.int32))
            keys=cp.empty(offset,cp.uint64)
            self.kernel(((maxsize+255)//256,len(meta)),(256,),(packed,desc,keys,np.int32(len(meta))))
            ordered=cp.sort(keys)
            selected=cp.asnumpy(ordered[cp.asarray(np.asarray(indices,np.int32))])
        ids=(selected>>np.uint64(32)).astype(np.int64)
        np.testing.assert_array_equal(ids,np.repeat(np.arange(len(meta)),2))
        endpoints=(selected&np.uint64(0xffffffff)).astype(np.uint32).view(np.float32).astype(np.float64).reshape(-1,2)
        result=[];checks=0
        for a,(lo,hi),frac,threshold in zip(footprints,endpoints,fractions,thresholds):
            value=float(lo+frac*(hi-lo))
            guard=.002+max(a.shape)*.00005
            if threshold is None or abs(value-threshold)<=guard:
                value=thickness_pixels(a,threshold);checks+=1
            result.append(value)
        with self.lock:
            self.owner.thickness_calls+=len(footprints)
            self.owner.boundary_cpu_checks+=checks
        return result
