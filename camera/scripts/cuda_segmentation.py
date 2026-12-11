"""CUDA color lookup and integer separable local statistics; CPU component validation retained."""
import cv2
import numpy as np
from cuda_stream_pool import worker_stream
from stripe_detector import odd,finish

def build_lut():
    # One packed 32-bit entry for each 8-bit BGR combination. Generate from
    # this host's OpenCV, preserving its exact quantized color semantics.
    table=np.empty((256,256,256),np.uint32)
    g,r=np.indices((256,256),dtype=np.uint8)
    bgr=np.empty((256,256,3),np.uint8)
    bgr[:,:,1]=g;bgr[:,:,2]=r
    for b in range(256):
        bgr[:,:,0]=b
        gray=cv2.cvtColor(bgr,cv2.COLOR_BGR2GRAY)
        hsv=cv2.cvtColor(bgr,cv2.COLOR_BGR2HSV)
        lab=cv2.cvtColor(bgr,cv2.COLOR_BGR2LAB)
        a=lab[:,:,1].astype(np.int32)-128
        z=lab[:,:,2].astype(np.int32)-128
        neutral=(hsv[:,:,1]<=85)|(a*a+z*z<18**2)
        yellow=(hsv[:,:,0]>=15)&(hsv[:,:,0]<=42)&(hsv[:,:,1]>=65)&(lab[:,:,2]>=142)&(gray>=12)
        table[b]=gray.astype(np.uint32)|(lab[:,:,2].astype(np.uint32)<<8)|(neutral.astype(np.uint32)<<16)|(yellow.astype(np.uint32)<<17)
    return table.ravel()

KERNEL=r'''
__device__ int reflect101(int x,int n){
    if(n==1)return 0;
    int p=2*n-2;x=x%p;if(x<0)x+=p;
    return x<n?x:p-x;
}
extern "C" __global__ void encode(const unsigned char* image,const unsigned char* valid,
    const unsigned int* lut,unsigned int* color,int n){
    int i=blockIdx.x*blockDim.x+threadIdx.x;
    if(i>=n)return;
    int key=(image[3*i]<<16)|(image[3*i+1]<<8)|image[3*i+2];
    color[i]=lut[key]|((valid[i]==255)?(1u<<18):0u);
}
extern "C" __global__ void horizontal(const unsigned int* color,int* sums,int h,int w,int rad){
    int i=blockIdx.x*blockDim.x+threadIdx.x;
    if(i>=h*w)return;
    int r=i/w,c=i%w,s0=0,s1=0,s2=0;
    for(int d=-rad;d<=rad;d++){
        unsigned int v=color[r*w+reflect101(c+d,w)];
        int good=(v>>18)&1;
        s0+=good;s1+=good*(v&255);s2+=good*((v>>8)&255);
    }
    sums[3*i]=s0;sums[3*i+1]=s1;sums[3*i+2]=s2;
}
extern "C" __global__ void classify(const unsigned int* color,const int* sums,
    unsigned char* gray,unsigned char* center,unsigned char* edge,int h,int w,int rad,int bright,double norm){
    int i=blockIdx.x*blockDim.x+threadIdx.x;
    if(i>=h*w)return;
    int r=i/w,c=i%w,s0=0,s1=0,s2=0;
    for(int d=-rad;d<=rad;d++){
        int j=3*(reflect101(r+d,h)*w+c);
        s0+=sums[j];s1+=sums[j+1];s2+=sums[j+2];
    }
    unsigned int v=color[i];
    float g=(float)(v&255),b=(float)((v>>8)&255);
    float weight=(float)(s0*norm);
    float den=fmaxf(weight,1.e-6f);
    float bg=(float)(s1*norm)/den;
    float local_b=(float)(s2*norm)/den;
    float signed_luma=bright?g-bg:bg-g;
    int support=((v>>18)&1)&&weight>=.65f;
    int neutral=(v>>16)&1,yellow=(v>>17)&1;
    gray[i]=(unsigned char)g;
    center[i]=(support&&neutral&&!yellow&&signed_luma>=fmaxf(8.f,.10f*bg))?255:0;
    edge[i]=(support&&yellow&&(b-local_b)>=7.f)?255:0;
}
'''

class CudaDetector:
    def __init__(self,cp,rolling=False,lut=None):
        self.cp=cp;self.device=cp.cuda.Device().id
        self.lut=cp.asarray(build_lut()) if lut is None else lut
        if self.lut.dtype!=cp.uint32 or self.lut.shape!=(256**3,) or self.lut.device.id!=self.device:
            raise ValueError('invalid device color lookup')
        self.rolling=bool(rolling)
        self.kernels=tuple(cp.RawKernel(KERNEL,k,options=('--fmad=false','--prec-div=true')) for k in ('encode','horizontal','classify'))
        if self.rolling:
            from cuda_window_roll import KERNEL as ROLL
            self.roll=tuple(cp.RawKernel(ROLL,k,options=('--fmad=false','--prec-div=true')) for k in ('horizontal_roll','classify_roll'))
        cp.cuda.get_current_stream().synchronize()
        # Compile before the first measured frame.
        self.raw(np.zeros((3,3,3),np.uint8),np.full((3,3),255,np.uint8),.005,'bright')
    def raw(self,image,valid,resolution,polarity):
        if image.ndim!=3 or image.shape[2]!=3 or valid.shape!=image.shape[:2] or min(valid.shape)<=0 or resolution<=0:
            raise ValueError('invalid BEV input')
        if image.dtype!=np.uint8 or valid.dtype!=np.uint8:raise ValueError('expected uint8 input')
        if polarity not in ('bright','dark'):raise ValueError('explicit floor polarity required')
        cp=self.cp
        with worker_stream(cp,self.device):
            im=cp.asarray(np.ascontiguousarray(image));mask=cp.asarray(np.ascontiguousarray(valid))
            return tuple(cp.asnumpy(x) for x in self.raw_device(im,mask,resolution,polarity))
    def raw_device(self,im,mask,resolution,polarity):
        """Consume device arrays in the caller's current stream; no host round trip."""
        cp=self.cp
        if not isinstance(im,cp.ndarray) or not isinstance(mask,cp.ndarray):
            raise TypeError('device arrays required')
        if im.device.id!=self.device or mask.device.id!=self.device:
            raise ValueError('CUDA device mismatch')
        if im.dtype!=cp.uint8 or mask.dtype!=cp.uint8 or im.shape!=mask.shape+(3,) or mask.ndim!=2:
            raise ValueError('invalid device image')
        if not im.flags.c_contiguous or not mask.flags.c_contiguous:
            raise ValueError('contiguous CUDA input required')
        if min(mask.shape)<=0 or resolution<=0 or polarity not in ('bright','dark'):
            raise ValueError('invalid segmentation geometry or polarity')
        h,w=mask.shape;n=h*w;k=odd(.15/resolution);rad=k//2
        if 255*k*k>np.iinfo(np.int32).max:raise ValueError('local window too large')
        grid=((n+255)//256,);block=(256,);dims=(np.int32(h),np.int32(w),np.int32(rad))
        color=cp.empty(n,cp.uint32);sums=cp.empty((n,3),cp.int32)
        gray=cp.empty((h,w),cp.uint8);center=cp.empty_like(gray);edge=cp.empty_like(gray)
        self.kernels[0](grid,block,(im,mask,self.lut,color,np.int32(n)))
        args=(color,sums,gray,center,edge,*dims,np.int32(polarity=='bright'),np.float64(1./(k*k)))
        if self.rolling:
            horizontal=h*((w+15)//16);vertical=((h+15)//16)*w
            self.roll[0](((horizontal+255)//256,),block,(color,sums,*dims))
            self.roll[1](((vertical+255)//256,),block,args)
        else:
            self.kernels[1](grid,block,(color,sums,*dims))
            self.kernels[2](grid,block,args)
        return center,edge,gray
    def __call__(self,image,valid,resolution,polarity='bright'):
        center,edge,gray=self.raw(image,valid,resolution,polarity)
        return finish(center,edge,gray,valid==255,resolution)
