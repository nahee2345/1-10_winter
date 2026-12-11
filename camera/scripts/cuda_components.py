"""GPU connected components, bounding statistics and 5x5 chamfer thickness.

Keep OpenCV min-area rectangles and contour filling; ambiguous thickness
decisions are explicitly checked with the original host implementation.
"""
import threading
from functools import partial
import numpy as np
from stripe_detector import components,thickness_pixels,finish

KERNEL=r'''
extern "C" __global__ void stats(const int* labels,int* st,int h,int w){
    int i=blockIdx.x*blockDim.x+threadIdx.x;
    if(i>=h*w)return;
    int k=labels[i];if(k==0)return;
    int y=i/w,x=i%w;int* t=st+5*k;
    atomicMin(t,x);atomicMin(t+1,y);
    atomicMax(t+2,x);atomicMax(t+3,y);atomicAdd(t+4,1);
}
__device__ int metric(int x,int y){
    int u=max(abs(x),abs(y)),v=min(abs(x),abs(y));
    return u>=2*v ? (u-2*v)*65536+v*143976 :
                    (u-v)*143976+(2*v-u)*91750;
}
__device__ void probe(const unsigned char* m,int h,int w,int r,int c,int dy,int dx,int& best){
    int cost=metric(dx,dy);
    if(cost>=best)return;
    int y=r+dy,x=c+dx;
    if(y<0||y>=h||x<0||x>=w||m[y*w+x]==0)best=cost;
}
extern "C" __global__ void chamfer(const unsigned char* m,float* out,int h,int w){
    int i=blockIdx.x*blockDim.x+threadIdx.x;
    if(i>=h*w)return;
    if(!m[i]){out[i]=0;return;}
    int r=i/w,c=i%w;
    // Exact axial distance to the implicit zero padding is an upper bound.
    int best=min(min(r+1,h-r),min(c+1,w-c))*65536;
    // Any unseen offset has chamfer distance >= its Chebyshev radius.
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
    out[i]=(float)best*(1.f/65536.f);
}
'''

class CudaComponents:
    def __init__(self,cp,batched=False,paired=False,joint=False,rank_only=False):
        self.rank_only=bool(rank_only)
        if rank_only and not joint:raise ValueError('rank decisions require joint components')
        self.joint=bool(joint)
        if self.joint and not (batched and paired):raise ValueError('joint thickness requires batched and paired components')
        self.paired=bool(paired)
        self.batched=bool(batched)
        from cupyx.scipy.ndimage import label
        self.cp=cp;self.device=cp.cuda.Device().id;self.label=label
        self.stats=cp.RawKernel(KERNEL,'stats')
        self.distance=cp.RawKernel(KERNEL,'chamfer')
        self.lock=threading.Lock();self.boundary_cpu_checks=0;self.thickness_calls=0
        self.labels(np.eye(3,dtype=np.uint8))
        self.thickness(np.ones((3,3),np.uint8),5.)
        if self.batched:
            from cuda_thickness_batch import BatchThickness
            self.batch=BatchThickness(cp,self.device,KERNEL,self.lock,self)
            self.batch([np.ones((3,3),np.uint8)],5.)
        if self.rank_only:
            from cuda_rank_decision import RankDecision
            self.decision=RankDecision(cp,self,KERNEL)
    def labels(self,mask):
        cp=self.cp;h,w=mask.shape
        with cp.cuda.Device(self.device),cp.cuda.Stream(non_blocking=True):
            binary=cp.asarray(np.ascontiguousarray(mask!=0))
            labels,n=self.label(binary,structure=np.ones((3,3),bool))
            n=int(n)+1
            st=cp.empty((n,5),cp.int32);st[:]=cp.asarray(np.array([w,h,-1,-1,0],np.int32))
            self.stats(((h*w+255)//256,),(256,),(labels,st,np.int32(h),np.int32(w)))
            host=cp.asnumpy(st);lab=cp.asnumpy(labels)
        host[1:,2:4]-=host[1:,:2]-1
        return n,lab,host
    def distances(self,footprint):
        # The caller owns the current CUDA stream.
        cp=self.cp;h,w=footprint.shape
        m=cp.asarray(np.ascontiguousarray(footprint,dtype=np.uint8))
        d=cp.empty((h,w),cp.float32)
        self.distance(((h*w+255)//256,),(256,),(m,d,np.int32(h),np.int32(w)))
        return d
    def thickness(self,footprint,threshold):
        cp=self.cp
        with cp.cuda.Device(self.device),cp.cuda.Stream(non_blocking=True):
            d=self.distances(footprint)
            values=d[d>0]
            n=int(values.size)
            if not n:raise ValueError('empty footprint')
            rank=.9*(n-1);lo=int(np.floor(rank));hi=int(np.ceil(rank))
            ordered=cp.sort(values)
            endpoints=cp.asnumpy(ordered[lo:hi+1]).astype(np.float64)
            value=float(endpoints[0]+(rank-lo)*(endpoints[-1]-endpoints[0]))
        # OpenCV may use a floating-point optimized implementation instead
        # of its fixed-point chamfer weights. Preserve its decision near the
        # threshold; use a conservative bound for supported raster sizes.
        guard=.002+max(footprint.shape)*.00005
        boundary=threshold is None or abs(value-threshold)<=guard
        with self.lock:
            self.thickness_calls+=1
            if boundary:self.boundary_cpu_checks+=1
        return thickness_pixels(footprint,threshold) if boundary else value
    def __call__(self,mask,resolution,width):
        return components(mask,resolution,width,labeler=self.labels,thickness_fn=self.thickness,
                          thickness_batch=self.batch if self.batched else None)
    def finish(self,raw_center,raw_edge,gray8,good,resolution):
        if self.joint:
            from component_joint import finish_joint
            return finish_joint(raw_center,raw_edge,gray8,good,resolution,self.labels,self.batch.mixed,self.decision if self.rank_only else None)
        if not self.paired:
            return finish(raw_center,raw_edge,gray8,good,resolution,component_filter=self)
        from component_packing import paired_labels
        white,yellow=paired_labels(raw_center,raw_edge,self.labels)
        def filtered(mask,res,width):
            labels=white if width==.03 else yellow
            return components(mask,res,width,labeler=lambda _:labels,thickness_fn=self.thickness,
                              thickness_batch=self.batch if self.batched else None)
        return finish(raw_center,raw_edge,gray8,good,resolution,component_filter=filtered)
