#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
namespace tt02 {
struct Point { double s,x,y,c; };
struct Pose { double x,y,yaw,c; };
struct Route {
 std::vector<Point> p;
 static double wrap(double v,double len){return std::fmod(std::fmod(v,len)+len,len);}
 double length() const {return p.back().s;}
 double centerLength() const {return p.back().c;}
 static Route read(const std::string &file){
   Route r;std::ifstream in(file);std::string line;
   while(std::getline(in,line)){
     std::replace(line.begin(),line.end(),',',' ');
     std::istringstream row(line);Point a;
     if(!(row>>a.s>>a.x>>a.y>>a.c)||(!r.p.empty()&&(a.s<=r.p.back().s||a.c<=r.p.back().c)))
       throw std::runtime_error("invalid traffic route");
     r.p.push_back(a);
   }
   if(r.p.size()<3||r.p.front().s!=0||r.p.front().c!=0||std::abs(r.centerLength()-100)>.02)
     throw std::runtime_error("missing traffic route");
   return r;
 }
 Pose at(double s,bool center=false) const {
   s=wrap(s,center?centerLength():length());
   auto b=std::upper_bound(p.begin(),p.end(),s,[center](double v,const Point &q){return v<(center?q.c:q.s);});
   auto a=b-1;const double f=(s-(center?a->c:a->s))/((center?b->c:b->s)-(center?a->c:a->s));
   return {a->x+f*(b->x-a->x),a->y+f*(b->y-a->y),std::atan2(b->y-a->y,b->x-a->x),a->c+f*(b->c-a->c)};
 }
};
struct Target {std::string name;Route route;double initial,s,speed;};
inline bool overlap(Pose a,Pose b,double pad=.015){
 // SAT, 500x250mm rectangle centered 128.5mm ahead of rear axle.
 const double ax=std::cos(a.yaw),ay=std::sin(a.yaw),bx=std::cos(b.yaw),by=std::sin(b.yaw);
 const double dx=b.x+.1285*bx-a.x-.1285*ax,dy=b.y+.1285*by-a.y-.1285*ay;
 for(auto u:std::array<std::array<double,2>,4>{{{ax,ay},{-ay,ax},{bx,by},{-by,bx}}}){
   const double x=u[0],y=u[1];
   const double ra=(.25+pad)*std::abs(x*ax+y*ay)+(.125+pad)*std::abs(-x*ay+y*ax);
   const double rb=(.25+pad)*std::abs(x*bx+y*by)+(.125+pad)*std::abs(-x*by+y*bx);
   if(std::abs(dx*x+dy*y)>=ra+rb)return false;
 }
 return true;
}
inline bool merging(const Target &a,const Target &b,double c){
 for(double ahead=0;ahead<=3.01;ahead+=.25){
   auto p=a.route.at(c+ahead,true),q=b.route.at(c+ahead,true);
   if(std::hypot(p.x-q.x,p.y-q.y)<.36)return true;
 }
 return false;
}
inline std::array<double,3> advance_traffic(const std::vector<Target>& t,double dt){
 if(t.size()<2||t.size()>3||dt<0||dt>.025)throw std::runtime_error("invalid traffic step");
 std::array<Pose,3> p;std::array<double,3> ds{};
 const double len=t[0].route.centerLength();
 for(int i=0;i<int(t.size());++i)p[i]=t[i].route.at(t[i].s);
 for(int i=0;i<int(t.size());++i){
   double v=t[i].speed;
   for(int j=0;j<int(t.size());++j)if(i!=j){
     double gap=Route::wrap(p[j].c-p[i].c,len);
     if(gap<1e-6&&j>i)continue;
     if(gap<3.5&&merging(t[i],t[j],p[i].c))
       v=std::min(v,std::max(0.,(gap-1.2)*1.1));
   }
   ds[i]=v*dt;
 }
 // Try simultaneous movement, then all subsets. Never command overlapping
 // padded rectangles at start, midpoint or endpoint of the short step.
 int best=0;double score=-1;
 for(int mask=(1<<t.size())-1;mask>=0;--mask){
   bool ok=true;double progress=0;
   for(int i=0;i<int(t.size());++i)if(mask&(1<<i))progress+=ds[i];
   if(progress<=score)continue;
   for(double f:{0.,.5,1.}){
     std::array<Pose,3> q;
     for(int i=0;i<int(t.size());++i)q[i]=t[i].route.at(t[i].s+((mask&(1<<i))?ds[i]*f:0.));
     for(int i=0;i<int(t.size());++i)for(int j=i+1;j<int(t.size());++j)if(overlap(q[i],q[j]))ok=false;
   }
   if(ok){best=mask;score=progress;}
 }
 if(score<0)throw std::runtime_error("traffic initial envelope overlap");
 for(int i=0;i<int(t.size());++i)if(!(best&(1<<i)))ds[i]=0.;
 return ds;
}
}
