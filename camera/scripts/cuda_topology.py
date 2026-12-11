"""CUDA Zhang-Suen thinning, exact same deletion lookup as CPU reference."""
import numpy as np
from cuda_stream_pool import worker_stream
from lane_topology import _DELETE_LUT

KERNEL=r'''
extern "C" __global__ void thin_phase(
    const unsigned char* a,unsigned char* b,const unsigned char* lut,
    int h,int w,int* flags,int iteration){
    int i=blockIdx.x*blockDim.x+threadIdx.x;
    int removed=0;
    if(i<h*w){
        unsigned char keep=a[i];
        if(keep){
            int r=i/w,c=i%w;
            int n=0;
            if(r>0){
                n|=a[i-w];
                if(c+1<w)n|=a[i-w+1]<<1;
                if(c>0)n|=a[i-w-1]<<7;
            }
            if(c+1<w)n|=a[i+1]<<2;
            if(r+1<h){
                if(c+1<w)n|=a[i+w+1]<<3;
                n|=a[i+w]<<4;
                if(c>0)n|=a[i+w-1]<<5;
            }
            if(c>0)n|=a[i-1]<<6;
            removed=lut[n]!=0;
            if(removed)keep=0;
        }
        b[i]=keep;
    }
    // One atomic per block only when a pixel was removed.
    if(__syncthreads_or(removed) && threadIdx.x==0)atomicOr(flags+iteration,1);
}
'''

class CudaThinner:
    def __init__(self,cp,paired=False,cropped=False):
        self.cropped=bool(cropped)
        if self.cropped and not paired:raise ValueError('cropped thinning requires pairing')
        self.paired=bool(paired)
        self.cp=cp;self.device=cp.cuda.Device().id
        self.kernel=cp.RawKernel(KERNEL,'thin_phase')
        self.luts=tuple(cp.asarray(x) for x in _DELETE_LUT)
        cp.cuda.get_current_stream().synchronize()
        self(np.zeros((3,3),np.uint8))
    def __call__(self,mask):
        if mask.ndim!=2 or min(mask.shape)<=0:raise ValueError('invalid thinning mask')
        return self._run(mask,max(mask.shape))
    def pair(self,first,second):
        if first.ndim!=2 or first.shape!=second.shape or min(first.shape)<=0:
            raise ValueError('invalid paired thinning masks')
        if self.cropped:
            from topology_packing import cropped_pair
            return cropped_pair(first,second,self._run)
        h,w=first.shape
        # A permanent zero row separates both independent 8-neighbour images.
        # Deletion cannot create a connection across the separator.
        joined=np.zeros((2*h+1,w),np.uint8)
        joined[:h]=first>0;joined[h+1:]=second>0
        out=self._run(joined,max(h,w))
        if np.any(out[h]):raise RuntimeError('thinning separator changed')
        return out[:h],out[h+1:]
    def _run(self,mask,limit):
        cp=self.cp;h,w=mask.shape
        # Explicit thread-local stream and scratch; scale workers share no buffers.
        with worker_stream(cp,self.device) as stream:
            a=cp.asarray(np.ascontiguousarray(mask>0,dtype=np.uint8))
            b=cp.empty_like(a);grid=((h*w+255)//256,)
            # Four complete iterations per host convergence check. Once stable,
            # later phases are identical; the original iteration limit is retained.
            for start in range(0,limit,4):
                batch=min(4,limit-start)
                flags=cp.zeros(batch,dtype=cp.int32)
                for j in range(batch):
                    for lut in self.luts:
                        self.kernel(grid,(256,),(a,b,lut,np.int32(h),np.int32(w),flags,np.int32(j)))
                        a,b=b,a
                if np.any(cp.asnumpy(flags)==0):
                    return cp.asnumpy(a)
            raise RuntimeError('CUDA thinning did not converge')
