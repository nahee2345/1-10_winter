// Sequential directional tracking core; no approximation or fast-math.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace {
struct Point { double x,y; };
double median(std::vector<double>& a) {
    const auto hi=a.begin()+a.size()/2;
    std::nth_element(a.begin(),hi,a.end());
    const double v=*hi;
    if(a.size()%2)return v;
    return (*std::max_element(a.begin(),hi)+v)*.5;
}
double norm(double x,double y){return std::sqrt(x*x+y*y);}
}
extern "C" int walk_stripe(const double* xy,int n,const int32_t* grid,
    int bh,int bw,const int32_t* labels,int h,int w,int id,int x0,int y0,
    double res,double width,double radius,double px,double py,double* points) {
    if(n<=0||bh<=0||bw<=0||h<=0||w<=0||!(res>0)||!(width>0))return -1;
    try {
        std::vector<unsigned char> visited(n,0);
        std::vector<int> local,idx;
        std::vector<double> xs,ys,along,lateral;
        double dx=1.,dy=0.;
        int count=1;points[0]=px;points[1]=py;
        const double rp=radius/res;
        const double steps[]={.04,.025,.015};
        for(int iteration=0;iteration<250;iteration++){
            double row=h-.5-px/res-y0,col=w/2.-.5-py/res-x0;
            int r0=std::max(0,(int)std::floor(row-rp)-1),r1=std::min(bh,(int)std::ceil(row+rp)+2);
            int c0=std::max(0,(int)std::floor(col-rp)-1),c1=std::min(bw,(int)std::ceil(col+rp)+2);
            local.clear();along.clear();lateral.clear();
            for(int r=r0;r<r1;r++)for(int c=c0;c<c1;c++){
                int k=grid[r*bw+c];if(k<0)continue;
                if(k>=n)return -1;
                double x=xy[2*k]-px,y=xy[2*k+1]-py;
                local.push_back(k);along.push_back(x*dx+y*dy);lateral.push_back(x*(-dy)+y*dx);
            }
            bool chosen=false;double cx=0,cy=0,ux=0,uy=0;
            for(double step:steps){
                idx.clear();xs.clear();ys.clear();
                for(size_t k=0;k<local.size();k++){
                    int q=local[k];
                    if(!visited[q]&&along[k]>=step*.55&&along[k]<=step*1.45&&std::abs(lateral[k])<=width*.8+step*.55){
                        idx.push_back(q);xs.push_back(xy[2*q]);ys.push_back(xy[2*q+1]);
                    }
                }
                if(idx.size()<2)continue;
                cx=median(xs);cy=median(ys);
                double vx=cx-px,vy=cy-py,len=norm(vx,vy);
                if(len<.008)continue;
                ux=vx/len;uy=vy/len;
                if(ux*dx+uy*dy<.65)continue;
                int ns=std::max(3,(int)(len/res)+1),supported=0;
                bool inside=true;
                const double fraction=1./(ns-1);
                for(int k=0;k<ns;k++){
                    double t=(k==ns-1)?1.:k*fraction;
                    double x=px+t*vx,y=py+t*vy;
                    int rr=(int)std::nearbyint(h-.5-x/res),cc=(int)std::nearbyint(w/2.-.5-y/res);
                    if(rr<0||rr>=h||cc<0||cc>=w){inside=false;break;}
                    if(labels[rr*w+cc]==id)supported++;
                }
                if(!inside||double(supported)/ns<.9)continue;
                bool loop=false;
                if(count>5)for(int k=0;k<count-4;k++){
                    if(norm(points[2*k]-cx,points[2*k+1]-cy)<.018){loop=true;break;}
                }
                if(loop)continue;
                chosen=true;break;
            }
            if(!chosen)break;
            for(int k:idx)visited[k]=1;
            for(int k:local)if(norm(xy[2*k]-px,xy[2*k+1]-py)<.012)visited[k]=1;
            px=cx;py=cy;points[2*count]=px;points[2*count+1]=py;count++;
            dx=.35*dx+.65*ux;dy=.35*dy+.65*uy;
            double length=norm(dx,dy);dx/=length;dy/=length;
        }
        return count;
    }catch(...){return -1;}
}
