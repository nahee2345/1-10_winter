"""Explicit CUDA image remapping backend. No silent CPU fallback."""
import numpy as np

KERNEL=r'''
__device__ int pixel(const unsigned char* src,int x,int y,int c,int w,int h,int ch){
    return (x>=0 && x<w && y>=0 && y<h) ? src[(y*w+x)*ch+c] : 0;
}
extern "C" __global__ void remap_fixed(
    const unsigned char* src,const short* xy,const unsigned short* frac,
    unsigned char* dst,int w,int h,int ch,int n){
    int i=blockDim.x*blockIdx.x+threadIdx.x;
    if(i>=n)return;
    int x=xy[2*i],y=xy[2*i+1],u=frac[i]&31,v=(frac[i]>>5)&31;
    int a=(32-u)*(32-v),b=u*(32-v),c=(32-u)*v,d=u*v;
    for(int k=0;k<ch;k++){
        int sum=a*pixel(src,x,y,k,w,h,ch)+b*pixel(src,x+1,y,k,w,h,ch)
              +c*pixel(src,x,y+1,k,w,h,ch)+d*pixel(src,x+1,y+1,k,w,h,ch);
        dst[i*ch+k]=(unsigned char)((sum+512)>>10);
    }
}
'''

class PreparedBEV:
    def __init__(self,resolution,im,mask,raw_candidates=None):
        self.resolution=resolution;self.im=im;self.mask=mask
        self.raw_candidates=raw_candidates
    def project(self,image,valid):
        return self.im,self.mask

class CudaProjection:
    def __init__(self):
        try:import cupy as cp
        except ImportError as e:raise RuntimeError('CUDA backend requires compatible CuPy') from e
        if cp.cuda.runtime.getDeviceCount()<1:raise RuntimeError('CUDA device unavailable')
        self.cp=cp;self.kernel=cp.RawKernel(KERNEL,'remap_fixed')
        self.maps={};self.support={}
        # Compile and launch before accepting frames.
        sample=cp.zeros((2,2),dtype=cp.uint8)
        xy=cp.zeros((1,1,2),dtype=cp.int16);frac=cp.zeros((1,1),dtype=cp.uint16)
        self.remap(sample,(xy,frac));cp.cuda.Stream.null.synchronize()
    def device_maps(self,name,owner,maps):
        entry=self.maps.get(name)
        if entry is None or entry[0] is not owner:
            self.maps[name]=(owner,tuple(self.cp.asarray(np.ascontiguousarray(m)) for m in maps))
            self.support.pop(name,None)
        return self.maps[name][1]
    def remap(self,src,maps):
        cp=self.cp;xy,frac=maps
        if src.dtype!=cp.uint8 or xy.dtype!=cp.int16 or frac.dtype!=cp.uint16:
            raise ValueError('expected uint8 image and OpenCV fixed point maps')
        if src.ndim not in (2,3) or (src.ndim==3 and src.shape[2]!=3):
            raise ValueError('unsupported image layout')
        if not src.flags.c_contiguous:src=cp.ascontiguousarray(src)
        h,w=src.shape[:2];ch=1 if src.ndim==2 else 3
        rows,cols=frac.shape
        if xy.shape!=(rows,cols,2):raise ValueError('invalid remap shape')
        out=cp.empty((rows,cols) if ch==1 else (rows,cols,ch),dtype=cp.uint8)
        n=rows*cols
        self.kernel(((n+255)//256,),(256,),(src,xy,frac,out,np.int32(w),np.int32(h),np.int32(ch),np.int32(n)))
        return out
    def frame(self,image,lens,valid,near,wide,debug=False,detector=None,polarity='bright',on_prepared=None):
        cp=self.cp
        if image.dtype!=np.uint8 or image.ndim!=3 or image.shape[2]!=3 or valid.shape!=image.shape[:2]:
            raise ValueError('invalid CUDA frame input')
        source=cp.asarray(np.ascontiguousarray(image))
        raw=source
        if lens is not None:
            raw=self.remap(source,self.device_maps('inject',lens,lens.inject_maps))
            rect=self.remap(raw,self.device_maps('rect',lens,lens.rect_maps))
        else:rect=raw
        dvalid=cp.asarray(np.ascontiguousarray(valid))
        outputs=[];prepared=[]
        def download(item):
            res,im,mask,candidates=item
            host_candidates=None if candidates is None else tuple(cp.asnumpy(x) for x in candidates)
            return PreparedBEV(res,cp.asnumpy(im),cp.asnumpy(mask),host_candidates)
        for name,bev in (('near',near),('wide',wide)):
            if bev is None:
                outputs.append(None)
                if on_prepared is not None:prepared.append(None)
                continue
            maps=self.device_maps(name,bev,bev.maps)
            out=self.remap(rect,maps)
            # Cache only immutable geometric support, not caller's validity image.
            if name not in self.support:self.support[name]=cp.asarray(bev.geometric)
            mask=(self.support[name]&(self.remap(dvalid,maps)==255)).astype(cp.uint8)*255
            out[mask==0]=0
            candidates=None if detector is None else detector.raw_device(out,mask,bev.resolution,polarity)
            item=(bev.resolution,out,mask,candidates)
            outputs.append(item)
            if on_prepared is not None:
                host=download(item);prepared.append(host)
                on_prepared(name,host)
        if on_prepared is None:
            prepared=[None if item is None else download(item) for item in outputs]
        return prepared[0],prepared[1],cp.asnumpy(raw) if debug else None,cp.asnumpy(rect) if debug else None
