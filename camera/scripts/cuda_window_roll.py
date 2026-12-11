"""Integer rolling-window kernels for the existing CUDA stripe detector."""
KERNEL=r'''
__device__ int reflect101(int x,int n){
    if(n==1)return 0;
    int p=2*n-2;x=x%p;if(x<0)x+=p;
    return x<n?x:p-x;
}
__device__ void add_color(unsigned int v,int sign,int& a,int& b,int& c){
    int good=(v>>18)&1;
    a+=sign*good;b+=sign*good*(int)(v&255);c+=sign*good*(int)((v>>8)&255);
}
extern "C" __global__ void horizontal_roll(const unsigned int* color,int* sums,int h,int w,int rad){
    const int span=16;
    int chunks=(w+span-1)/span;
    int t=blockIdx.x*blockDim.x+threadIdx.x;
    if(t>=h*chunks)return;
    int r=t/chunks,start=(t%chunks)*span;
    int end=min(start+span,w),s0=0,s1=0,s2=0;
    for(int d=-rad;d<=rad;d++)add_color(color[r*w+reflect101(start+d,w)],1,s0,s1,s2);
    for(int c=start;c<end;c++){
        int j=3*(r*w+c);
        sums[j]=s0;sums[j+1]=s1;sums[j+2]=s2;
        if(c+1<end){
            add_color(color[r*w+reflect101(c-rad,w)],-1,s0,s1,s2);
            add_color(color[r*w+reflect101(c+rad+1,w)],1,s0,s1,s2);
        }
    }
}
extern "C" __global__ void classify_roll(const unsigned int* color,const int* sums,
    unsigned char* gray,unsigned char* center,unsigned char* edge,int h,int w,int rad,int bright,double norm){
    const int span=16;
    int t=blockIdx.x*blockDim.x+threadIdx.x;
    if(t>=((h+span-1)/span)*w)return;
    int start=(t/w)*span,c=t%w,end=min(start+span,h),s0=0,s1=0,s2=0;
    for(int d=-rad;d<=rad;d++){
        int j=3*(reflect101(start+d,h)*w+c);
        s0+=sums[j];s1+=sums[j+1];s2+=sums[j+2];
    }
    for(int r=start;r<end;r++){
        int i=r*w+c;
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
        if(r+1<end){
            int j=3*(reflect101(r-rad,h)*w+c);
            int k=3*(reflect101(r+rad+1,h)*w+c);
            s0+=sums[k]-sums[j];s1+=sums[k+1]-sums[j+1];s2+=sums[k+2]-sums[j+2];
        }
    }
}
'''
