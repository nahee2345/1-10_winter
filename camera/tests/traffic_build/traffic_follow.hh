#pragma once
#include "traffic_scheduler.hh"
#include <limits>
namespace tt02 {
// A scan is sensor-relative, not opponent pose/truth. The known scripted
// guide supplies only the lookahead corridor. Rear axle to front scanner .390m.
inline double scan_gap(const Target &t, const std::vector<double>& ranges,
                       double angleMin,double angleStep) {
 const auto p=t.route.at(t.s);
 const double co=std::cos(p.yaw),si=std::sin(p.yaw);
 std::vector<std::array<double,3>> path;
 for(double d=.30;d<=4.51;d+=.05){
   auto q=t.route.at(t.s+d);
   const double dx=q.x-p.x,dy=q.y-p.y;
   path.push_back({dx*co+dy*si,-dx*si+dy*co,d});
 }
 double gap=std::numeric_limits<double>::infinity();
 for(size_t i=0;i<ranges.size();++i){
   const double r=ranges[i];
   if(!std::isfinite(r)||r<.05||r>=12.)continue;
   const double a=angleMin+angleStep*i,x=.390+r*std::cos(a),y=r*std::sin(a);
   // Reject own body returns and points outside the swept guide corridor.
   if(x>=-.14&&x<=.385&&std::abs(y)<=.135)continue;
   for(const auto &q:path){
     if(std::hypot(x-q[0],y-q[1])<=.18){
       gap=std::min(gap,std::max(0.,q[2]-.390));break;
     }
   }
 }
 return gap;
}
inline double follow_cap(double nominal,double gap,double age,bool valid){
 if(!valid||!std::isfinite(age)||age<-.02||age>.35||std::isnan(gap))return 0.;
 if(std::isinf(gap))return nominal;
 // Stationary-obstacle stopping envelope, 0.30m clearance, 0.25s
 // reaction allowance, 2.0m/s² nominal braking; age travel margin.
 const double usable=std::max(0.,gap-.30-nominal*std::max(0.,age));
 return std::min(nominal,std::max(0.,std::sqrt(.25+4.*usable)-.5));
}
// Linear-pass conservative collision interlock for scripted targets ONLY.
// No truth from ego is used. It is secondary to the measured LiDAR cap.
inline std::vector<double> advance_fleet(const std::vector<Target>& t,double dt){
 if(t.empty()||t.size()>10||dt<0||dt>.025)throw std::runtime_error("invalid fleet step");
 std::vector<double> ds(t.size());
 for(size_t i=0;i<t.size();++i)ds[i]=t[i].speed*dt;
 auto conflict=[&](size_t i,size_t j,double di,double dj){
   for(double f:{0.,.5,1.})
     if(overlap(t[i].route.at(t[i].s+di*f),t[j].route.at(t[j].s+dj*f)))return true;
   return false;
 };
 // Keep simultaneous progress whenever safe; eliminate conflicting motions.
 for(size_t pass=0;pass<=t.size();++pass){
   bool changed=false;
   for(size_t i=0;i<t.size();++i)for(size_t j=i+1;j<t.size();++j){
     if(!conflict(i,j,ds[i],ds[j]))continue;
     if(conflict(i,j,0.,0.))throw std::runtime_error("fleet initial envelope overlap");
     if(ds[i]>0&&!conflict(i,j,0.,ds[j])){ds[i]=0.;changed=true;}
     else if(ds[j]>0&&!conflict(i,j,ds[i],0.)){ds[j]=0.;changed=true;}
     else {ds[i]=ds[j]=0.;changed=true;}
   }
   if(!changed)return ds;
 }
 throw std::runtime_error("fleet interlock failed to converge");
}
}
