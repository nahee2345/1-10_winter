"""CUDA directional tracking; one block per anchored stripe."""
KERNEL=r'''
__device__ double norm2(double x,double y){return sqrt(x*x+y*y);}
__device__ double coordinate(int index,double origin,double res){
    return (origin-index-.5)*res;
}
__device__ double median_hist(const int* hist,int size,int n,double origin,double res){
    int lo=(n-1)/2,hi=n/2,total=0,a=-1,b=-1;
    for(int j=0;j<size;j++){
        total+=hist[j];
        if(a<0&&total>lo)a=j;
        if(total>hi){b=j;break;}
    }
    double x=coordinate(a,origin,res);
    return a==b?x:(x+coordinate(b,origin,res))*.5;
}
__device__ bool eligible(double x,double y,double dx,double dy,double step,double width){
    double along=x*dx+y*dy,lateral=x*(-dy)+y*dx;
    return along>=step*.55&&along<=step*1.45&&fabs(lateral)<=width*.8+step*.55;
}
extern "C" __global__ void track(const int* labels,int h,int w,const int* boxes,
    const double* anchors,double res,double width,double radius,
    unsigned char* visited,double* output,int* counts){
    int k=blockIdx.x,t=threadIdx.x;
    const int* box=boxes+5*k;
    int id=box[0],x0=box[1],y0=box[2],bw=box[3],bh=box[4];
    double* points=output+502*k;
    extern __shared__ int hist[];
    int* rh=hist;int* ch=hist+h;
    __shared__ double px,py,dx,dy,cx,cy,ux,uy;
    __shared__ int count,chosen,n;
    if(t==0){
        px=anchors[2*k];py=anchors[2*k+1];dx=1.;dy=0.;
        count=1;points[0]=px;points[1]=py;
    }
    __syncthreads();
    const double steps[3]={.04,.025,.015};
    const double rp=radius/res;
    for(int it=0;it<250;it++){
        double row=h-.5-px/res-y0,col=w/2.-.5-py/res-x0;
        int r0=y0+max(0,(int)floor(row-rp)-1),r1=y0+min(bh,(int)ceil(row+rp)+2);
        int c0=x0+max(0,(int)floor(col-rp)-1),c1=x0+min(bw,(int)ceil(col+rp)+2);
        int tw=max(0,c1-c0),size=max(0,r1-r0)*tw;
        if(t==0)chosen=-1;
        __syncthreads();
        for(int si=0;si<3;si++){
            double step=steps[si];
            for(int j=t;j<h+w;j+=blockDim.x)hist[j]=0;
            if(t==0)n=0;
            __syncthreads();
            for(int j=t;j<size;j+=blockDim.x){
                int r=r0+j/tw,c=c0+j%tw,p=r*w+c;
                if(labels[p]!=id||visited[p])continue;
                double x=coordinate(r,h,res)-px,y=coordinate(c,w/2.,res)-py;
                if(eligible(x,y,dx,dy,step,width)){
                    atomicAdd(rh+r,1);atomicAdd(ch+c,1);atomicAdd(&n,1);
                }
            }
            __syncthreads();
            if(t==0&&n>=2){
                cx=median_hist(rh,h,n,h,res);cy=median_hist(ch,w,n,w/2.,res);
                double vx=cx-px,vy=cy-py,len=norm2(vx,vy);
                if(len>=.008){
                    ux=vx/len;uy=vy/len;
                    if(ux*dx+uy*dy>=.65){
                        int ns=max(3,(int)(len/res)+1),supported=0;
                        bool inside=true;
                        double fraction=1./(ns-1);
                        for(int j=0;j<ns;j++){
                            double a=j==ns-1?1.:j*fraction;
                            int rr=(int)nearbyint(h-.5-(px+a*vx)/res);
                            int cc=(int)nearbyint(w/2.-.5-(py+a*vy)/res);
                            if(rr<0||rr>=h||cc<0||cc>=w){inside=false;break;}
                            supported+=labels[rr*w+cc]==id;
                        }
                        bool loop=false;
                        if(count>5)for(int j=0;j<count-4;j++)
                            if(norm2(points[2*j]-cx,points[2*j+1]-cy)<.018){loop=true;break;}
                        if(inside&&double(supported)/ns>=.9&&!loop)chosen=si;
                    }
                }
            }
            __syncthreads();
            if(chosen>=0)break;
        }
        if(chosen<0)break;
        double step=steps[chosen];
        for(int j=t;j<size;j+=blockDim.x){
            int r=r0+j/tw,c=c0+j%tw,p=r*w+c;
            if(labels[p]!=id)continue;
            double x=coordinate(r,h,res)-px,y=coordinate(c,w/2.,res)-py;
            if(eligible(x,y,dx,dy,step,width)||norm2(x,y)<.012)visited[p]=1;
        }
        __syncthreads();
        if(t==0){
            px=cx;py=cy;points[2*count]=px;points[2*count+1]=py;count++;
            dx=.35*dx+.65*ux;dy=.35*dy+.65*uy;
            double len=norm2(dx,dy);dx/=len;dy/=len;
        }
        __syncthreads();
    }
    if(t==0)counts[k]=count;
}
'''
