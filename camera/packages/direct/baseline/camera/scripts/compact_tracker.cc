// Direct label-grid tracker with exact coordinate histogram medians.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>
namespace {
double norm(double x,double y){return std::sqrt(x*x+y*y);}
double coordinate(int p,double origin,double res){return (origin-p-.5)*res;}
double median(const std::vector<int>& hist,int begin,int end,int n,double origin,double res){
    int lo=(n-1)/2,hi=n/2,total=0,a=-1,b=-1;
    for(int j=begin;j<end;j++){
        total+=hist[j];
        if(a<0&&total>lo)a=j;
        if(total>hi){b=j;break;}
    }
    const double x=coordinate(a,origin,res);
    return a==b?x:(x+coordinate(b,origin,res))*.5;
}
struct Sample{int r,c,index;double x,y,along,lateral;};
}
extern "C" int walk_compact(const int32_t* labels,int h,int w,int id,
    int x0,int y0,int bw,int bh,double res,double width,double radius,
    double px,double py,double* points){
    if(h<=0||w<=0||bw<=0||bh<=0||x0<0||y0<0||x0+bw>w||y0+bh>h||!(res>0)||!(width>0))return -1;
    try{
        std::vector<unsigned char> visited(size_t(bh)*bw,0);
        std::vector<int> rh(h),ch(w),chosen_idx;
        std::vector<double> xs(h),ys(w);
        for(int r=y0;r<y0+bh;r++)xs[r]=coordinate(r,h,res);
        for(int c=x0;c<x0+bw;c++)ys[c]=coordinate(c,w/2.,res);
        std::vector<Sample> local;
        double dx=1.,dy=0.;
        int count=1;points[0]=px;points[1]=py;
        const double rp=radius/res,steps[]={.04,.025,.015};
        for(int it=0;it<250;it++){
            const double row=h-.5-px/res-y0,col=w/2.-.5-py/res-x0;
            int r0=y0+std::max(0,(int)std::floor(row-rp)-1),r1=y0+std::min(bh,(int)std::ceil(row+rp)+2);
            int c0=x0+std::max(0,(int)std::floor(col-rp)-1),c1=x0+std::min(bw,(int)std::ceil(col+rp)+2);
            if(r0>=r1||c0>=c1)break;
            local.clear();
            for(int r=r0;r<r1;r++)for(int c=c0;c<c1;c++){
                if(labels[r*w+c]!=id)continue;
                double x=xs[r]-px,y=ys[c]-py;
                local.push_back({r,c,(r-y0)*bw+c-x0,x,y,x*dx+y*dy,x*(-dy)+y*dx});
            }
            bool chosen=false;double cx=0,cy=0,ux=0,uy=0;
            for(double step:steps){
                std::fill(rh.begin()+r0,rh.begin()+r1,0);
                std::fill(ch.begin()+c0,ch.begin()+c1,0);
                chosen_idx.clear();
                const double low=step*.55,high=step*1.45,side=width*.8+step*.55;
                for(const auto& q:local){
                    if(!visited[q.index]&&q.along>=low&&q.along<=high&&std::abs(q.lateral)<=side){
                        ++rh[q.r];++ch[q.c];chosen_idx.push_back(q.index);
                    }
                }
                int n=static_cast<int>(chosen_idx.size());
                if(n<2)continue;
                cx=median(rh,r0,r1,n,h,res);cy=median(ch,c0,c1,n,w/2.,res);
                double vx=cx-px,vy=cy-py,len=norm(vx,vy);
                if(len<.008)continue;
                ux=vx/len;uy=vy/len;
                if(ux*dx+uy*dy<.65)continue;
                int ns=std::max(3,(int)(len/res)+1),supported=0;
                bool inside=true;
                const double fraction=1./(ns-1);
                for(int k=0;k<ns;k++){
                    double t=k==ns-1?1.:k*fraction;
                    double x=px+t*vx,y=py+t*vy;
                    int rr=(int)std::nearbyint(h-.5-x/res),cc=(int)std::nearbyint(w/2.-.5-y/res);
                    if(rr<0||rr>=h||cc<0||cc>=w){inside=false;break;}
                    supported+=labels[rr*w+cc]==id;
                }
                if(!inside||double(supported)/ns<.9)continue;
                bool loop=false;
                if(count>5)for(int k=0;k<count-4;k++)
                    if(norm(points[2*k]-cx,points[2*k+1]-cy)<.018){loop=true;break;}
                if(loop)continue;
                chosen=true;break;
            }
            if(!chosen)break;
            for(int k:chosen_idx)visited[k]=1;
            for(const auto& q:local)if(norm(q.x,q.y)<.012)visited[q.index]=1;
            px=cx;py=cy;points[2*count]=px;points[2*count+1]=py;count++;
            dx=.35*dx+.65*ux;dy=.35*dy+.65*uy;
            double length=norm(dx,dy);dx/=length;dy/=length;
        }
        return count;
    }catch(...){return -1;}
}
