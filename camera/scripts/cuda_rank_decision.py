"""GPU bounded chamfer rank decisions; no full distance array or sort."""
import cv2
import numpy as np
from cuda_stream_pool import worker_stream

KERNEL=r'''
extern "C" __global__ void rank_counts(const unsigned char* masks,const int* meta,int* counts,int n){
    int k=blockIdx.y,i=blockIdx.x*blockDim.x+threadIdx.x;
    int off=meta[5*k],h=meta[5*k+1],w=meta[5*k+2];
    int low=meta[5*k+3],high=meta[5*k+4];
    const unsigned char* m=masks+off;
    int a=0,b=0;
    if(i<h*w && m[i]){
        int r=i/w,c=i%w;
        int best=min(min(min(r+1,h-r),min(c+1,w-c))*65536,high+1);
        // All unexamined points have cost at least their Chebyshev radius.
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
        a=best<=low;b=best<=high;
    }
    __shared__ int sa[256],sb[256];
    int t=threadIdx.x;sa[t]=a;sb[t]=b;__syncthreads();
    for(int d=128;d>0;d>>=1){
        if(t<d){sa[t]+=sa[t+d];sb[t]+=sb[t+d];}
        __syncthreads();
    }
    if(t==0){atomicAdd(counts+2*k,sa[0]);atomicAdd(counts+2*k+1,sb[0]);}
}
'''

def rank_status(n,lower,upper):
    if not 0<=lower<=upper<=n or n<=0:raise ValueError('invalid rank counts')
    rank=.9*(n-1)
    if lower>int(np.ceil(rank)):return True
    if upper<=int(np.floor(rank)):return False
    return None

class RankDecision:
    def __init__(self,cp,owner,base):
        self.cp=cp;self.owner=owner;self.device=owner.device
        self.kernel=cp.RawKernel(base+KERNEL,'rank_counts')
        self.calls=0;self.precise=0
        self([np.ones((3,3),np.uint8)],[.03],.005)
    def __call__(self,footprints,widths,resolution):
        if len(footprints)!=len(widths) or not np.isfinite(resolution) or resolution<=0:
            raise ValueError('invalid decision geometry')
        result=[];group=[];sizes=[];total=0
        for a,w in zip(footprints,widths):
            if a.ndim!=2 or min(a.shape)<=0 or not np.isfinite(w) or w<=0:
                raise ValueError('invalid footprint')
            if group and (len(group)>=256 or total+a.size>2_000_000):
                result.extend(self.group(group,sizes,resolution));group=[];sizes=[];total=0
            group.append(a);sizes.append(w);total+=a.size
        if group:result.extend(self.group(group,sizes,resolution))
        return result
    def group(self,footprints,widths,res):
        cp=self.cp;meta=[];parts=[];ns=[];limits=[];offset=0;maxsize=0
        for a,w in zip(footprints,widths):
            a=np.ascontiguousarray(a!=0,dtype=np.uint8)
            h,z=a.shape;n=cv2.countNonZero(a)
            if not n:raise ValueError('empty footprint')
            threshold=w*2.1/(2*res)
            # Strictly beyond the prior guard, also allowing float conversion.
            guard=.003+max(a.shape)*.00005
            if max(a.shape)>8192 or threshold+guard>8192:
                return [2*v*res<=w*2.1 for v,w in zip(self.owner.batch.mixed(
                    footprints,[x*2.1/(2*res) for x in widths]),widths)]
            low=int(np.floor((threshold-guard)*65536))
            high=int(np.floor((threshold+guard)*65536))
            meta.append((offset,h,z,low,high));parts.append(a.ravel());ns.append(n);limits.append(threshold)
            offset+=a.size;maxsize=max(maxsize,a.size)
        if offset>=2**31:raise ValueError('batch exceeds int32 offsets')
        with worker_stream(cp,self.device):
            packed=cp.asarray(np.concatenate(parts));desc=cp.asarray(np.asarray(meta,np.int32))
            counts=cp.zeros((len(meta),2),cp.int32)
            self.kernel(((maxsize+255)//256,len(meta)),(256,),(packed,desc,counts,np.int32(len(meta))))
            host=cp.asnumpy(counts)
        result=[rank_status(n,int(a),int(b)) for n,(a,b) in zip(ns,host)]
        ambiguous=[i for i,v in enumerate(result) if v is None]
        # Preserve the existing exact rank and boundary verification for
        # undecidable interpolation/guard cases, not a new threshold.
        if ambiguous:
            values=self.owner.batch.mixed([footprints[i] for i in ambiguous],[limits[i] for i in ambiguous])
            for i,v in zip(ambiguous,values):result[i]=2*v*res<=widths[i]*2.1
        with self.owner.lock:
            self.calls+=len(result);self.precise+=len(ambiguous)
        return result
