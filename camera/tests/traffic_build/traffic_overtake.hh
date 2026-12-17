#pragma once
#include "traffic_follow.hh"
#include <optional>
namespace tt02 {
inline double arc_at_center(const Route& r,double c){
 c=Route::wrap(c,r.centerLength());
 auto b=std::upper_bound(r.p.begin(),r.p.end(),c,[](double v,const Point&q){return v<q.c;});
 auto a=b-1;return a->s+(b->s-a->s)*(c-a->c)/(b->c-a->c);
}
inline double signed_station(double d,double len){return Route::wrap(d+len/2.,len)-len/2.;}
inline double smooth5(double x){x=std::clamp(x,0.,1.);return x*x*x*(10.+x*(-15.+6.*x));}
// Both guides must remain adjacent and straight, including the exit corridor.
// Coincident slots at 1/2-lane merges must never be mistaken for a free lane.
inline bool straight_adjacent(const Route& from,const Route& to,double c,double span=4.5){
 auto p=from.at(c,true);
 for(double d=0.;d<=span+.001;d+=.20){
   auto a=from.at(c+d,true),b=to.at(c+d,true);
   double sep=std::hypot(a.x-b.x,a.y-b.y);
   if(sep<.40||sep>.57||std::cos(a.yaw-p.yaw)<.997||std::cos(b.yaw-p.yaw)<.997)return false;
 }
 return true;
}
inline Route blend_route(const Route& from,const Route& to,double start,double length){
 Route result;result.p.reserve(from.p.size());
 const double lap=from.centerLength();
 for(const auto &a:from.p){
   auto b=to.at(a.c,true);
   const double d=Route::wrap(a.c-start,lap);
   // The second blend is far behind the active maneuver, solely to keep
   // the temporary route continuous at the closed-loop seam.
   const double w=smooth5(d/length)*(1.-smooth5((d-lap/2.)/length));
   Point q{0.,a.x+w*(b.x-a.x),a.y+w*(b.y-a.y),a.c};
   if(!result.p.empty()){
     auto prev=result.p.back();q.s=prev.s+std::hypot(q.x-prev.x,q.y-prev.y);
     if(q.s<=prev.s)throw std::runtime_error("invalid lane change route");
   }
   result.p.push_back(q);
 }
 return result;
}
struct ExternalCar {Pose pose;double vx=0.,vy=0.;};
struct LaneMotion {size_t home=0,lane=0,goal=0;bool changing=false,returning=false;double start=0.,length=1.6,last=-100.;int changes=0,returns=0,passes=0,leader=-1;bool passed=false;};
class FleetOvertake {
 std::vector<Route> lanes;
 std::vector<LaneMotion> states;
 public:
 FleetOvertake(std::vector<Route> r,const std::vector<Target>& t):lanes(std::move(r)){
   if(lanes.size()!=3)throw std::runtime_error("expected three guide slots");
   for(const auto &car:t){
     size_t best=0;double error=1e9;
     for(size_t j=0;j<lanes.size();++j){
       double e=0.;
       // Match full route shape, not just an initially coincident guide slot.
       for(double c=0.;c<100.;c+=5.){
         auto a=car.route.at(c,true),b=lanes[j].at(c,true);e+=std::hypot(a.x-b.x,a.y-b.y);
       }
       if(e<error){error=e;best=j;}
     }
     LaneMotion m;m.home=m.lane=m.goal=best;states.push_back(m);
   }
 }
 const LaneMotion& state(size_t i)const{return states.at(i);}
 bool active(size_t i)const{return states.at(i).changing;}
 void reset(std::vector<Target>& t){
   for(size_t i=0;i<t.size();++i){size_t h=states[i].home;t[i].route=lanes[h];t[i].s=t[i].initial;states[i]=LaneMotion{};states[i].home=states[i].lane=states[i].goal=h;}
 }
 void finish(std::vector<Target>& t,size_t i,double now){
   auto &m=states[i];
   double c=t[i].route.at(t[i].s).c;
   if(m.leader>=0&&!m.passed&&signed_station(t[m.leader].route.at(t[m.leader].s).c-c,t[i].route.centerLength())<=-1.0){
     m.passed=true;++m.passes;
   }
   if(!m.changing)return;
   if(signed_station(c-m.start,t[i].route.centerLength())+1e-6<m.length)return;
   t[i].route=lanes[m.goal];t[i].s=arc_at_center(t[i].route,c);
   m.lane=m.goal;m.changing=false;m.last=now;
   if(m.returning){++m.returns;m.leader=-1;m.passed=false;}else ++m.changes;
 }
 bool try_change(std::vector<Target>& t,size_t i,double now,double nominal,double lidarGap,double lidarCap,
                 bool fresh,const std::vector<double>& actual,const std::optional<ExternalCar>& ego){
   auto &m=states[i];if(m.changing||!fresh||now-m.last<1.5)return false;
   const auto p=t[i].route.at(t[i].s);const double c=p.c,lap=t[i].route.centerLength();
   bool blocked=std::isfinite(lidarGap)&&lidarGap<4.5&&lidarCap<nominal-.12;
   // A fresh forward scan must see a vehicle; the scripted fleet's own
   // speed/station may anticipate a slower leader before braking starts.
   int leader=-1;double leaderGap=5.;
   if(std::isfinite(lidarGap)&&lidarGap<4.5){
     for(size_t j=0;j<t.size();++j)if(j!=i){
       auto q=t[j].route.at(t[j].s);
       double d=signed_station(q.c-c,lap);
       auto lane=lanes[m.lane].at(q.c,true);
       if(d>.35&&d<leaderGap&&std::hypot(q.x-lane.x,q.y-lane.y)<.23&&nominal>actual[j]+.15){
         blocked=true;leader=int(j);leaderGap=d;
       }
     }
   }
   const bool wantReturn=m.lane!=m.home&&now-m.last>=2.5&&!blocked&&(m.leader<0||m.passed);
   if(!blocked&&!wantReturn)return false;
   // When already tightly queued, a full vehicle cannot cross the lead
   // bumper safely; wait for the gap to open before steering.
   if(blocked&&lidarGap<.65)return false;
   size_t best=lanes.size();double bestScore=-1.;
   for(size_t j=0;j<lanes.size();++j){
     if(j==m.lane||(!blocked&&j!=m.home)||(j==m.home&&m.leader>=0&&!m.passed)||!straight_adjacent(lanes[m.lane],lanes[j],c))continue;
     double front=12.,rear=12.;bool clear=true;
     for(size_t k=0;k<t.size();++k)if(k!=i){
       auto q=t[k].route.at(t[k].s);double ds=signed_station(q.c-c,lap);
       auto dest=lanes[j].at(q.c,true);
       // Reserve the destination even for another vehicle that is
       // currently crossing towards it.
       bool inLane=std::hypot(q.x-dest.x,q.y-dest.y)<.27
           ||(states[k].changing&&states[k].goal==j);
       if(!inLane)continue;
       if(ds>=0.){front=std::min(front,ds);if(ds<1.25+std::max(0.,nominal-actual[k])*1.0)clear=false;}
       else{rear=std::min(rear,-ds);if(-ds<1.25+std::max(0.,actual[k]-actual[i])*1.5)clear=false;}
     }
     if(!clear||front<1.4||(blocked&&front<lidarGap+.55)||(!blocked&&front<4.5))continue;
     if(ego){
       // The front-only lidar cannot certify a rear gap. NPCs may use
       // simulator ego geometry for their own safety, never for ego control.
       for(double d=-3.;d<=5.;d+=.25){
         auto q=lanes[j].at(c+d,true);
         if(std::hypot(q.x-ego->pose.x,q.y-ego->pose.y)<.42){clear=false;break;}
       }
       if(!clear)continue;
     }
     double score=front+.10*rear+(j==m.home?.25:0.);
     if(score>bestScore){bestScore=score;best=j;}
   }
   if(best==lanes.size())return false;
   const double len=1.6;
   auto path=blend_route(lanes[m.lane],lanes[best],c,len);
   const double s=arc_at_center(path,c);
   // Check the whole swept maneuver at 0.1s intervals against predicted
   // target poses, including the leader in the original lane.
   const double v=std::max(.25,actual[i]),horizon=std::min(5.,len/v+1.);
   for(double time=0.;time<=horizon;time+=.10){
     double dist=std::min(nominal*time,v*time+.6*time*time);
     auto a=path.at(s+dist);
     for(size_t k=0;k<t.size();++k)if(k!=i){
       auto q=t[k].route.at(t[k].s+actual[k]*time);
       if(overlap(a,q,.045))return false;
     }
     if(ego){
       auto q=ego->pose;q.x+=ego->vx*time;q.y+=ego->vy*time;
       if(overlap(a,q,.07))return false;
     }
   }
   if(m.lane==m.home&&best!=m.home){m.leader=leader;m.passed=false;}
   t[i].route=std::move(path);t[i].s=s;
   m.goal=best;m.start=c;m.length=len;m.changing=true;m.returning=best==m.home;m.last=now;
   return true;
 }
};
}

