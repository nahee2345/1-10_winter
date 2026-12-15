// Scripted simulator-only targets. No ROS and no ego perception input.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/World.hh>
#include <gz/math/Pose3.hh>
namespace tt02 {
class ScriptedTraffic : public gz::sim::System,
 public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate {
 struct Point {double s,x,y;};
 struct Target {std::string name; double initial,s,speed;};
 std::vector<Point> route;
 std::vector<Target> targets;
 gz::sim::Entity world{gz::sim::kNullEntity};
 std::ofstream truth;
 double last=-1,logAt=-1;
 double wrap(double s) const {
   const auto len=route.back().s;return std::fmod(std::fmod(s,len)+len,len);
 }
 public:
 void Configure(const gz::sim::Entity &e,const std::shared_ptr<const sdf::Element> &cfg,
   gz::sim::EntityComponentManager &,gz::sim::EventManager &) override {
   world=e;
   std::ifstream in(cfg->Get<std::string>("route"));
   std::string line;
   while(std::getline(in,line)){
     std::replace(line.begin(),line.end(),',',' ');
     std::istringstream row(line);Point p;
     if(!(row>>p.s>>p.x>>p.y)||(!route.empty()&&p.s<=route.back().s))
       throw std::runtime_error("invalid scripted traffic route");
     route.push_back(p);
   }
   if(route.size()<3||route.front().s!=0||route.back().s<90)
     throw std::runtime_error("missing scripted traffic route");
   auto copy=cfg->Clone();
   for(auto t=copy->GetElement("target");t;t=t->GetNextElement("target")){
     auto s=t->Get<double>("offset");auto speed=t->Get<double>("speed");
     if(s<0||s>=route.back().s||speed<=0||speed>3.)
       throw std::runtime_error("invalid target configuration");
     targets.push_back({t->Get<std::string>("name"),s,s,speed});
   }
   if(targets.size()!=3)throw std::runtime_error("expected three traffic targets");
   truth.open(cfg->Get<std::string>("truth"));
   if(!truth)throw std::runtime_error("cannot open traffic truth");
   truth<<"sim_s,name,station_m,x,y,yaw_rad,speed_mps\n";
 }
 void PreUpdate(const gz::sim::UpdateInfo &info,gz::sim::EntityComponentManager &ecm) override {
   if(info.paused||targets.empty())return;
   const double now=std::chrono::duration<double>(info.simTime).count();
   if(last>=0&&now<last){for(auto &t:targets)t.s=t.initial;last=-1;logAt=-1;}
   if(last>=0&&now-last<.01)return;
   const double dt=last<0?0.:now-last;last=now;
   std::vector<double> ds;
   for(const auto &t:targets){
     double gap=route.back().s;
     for(const auto &other:targets)if(&other!=&t)gap=std::min(gap,wrap(other.s-t.s));
     ds.push_back(std::min(t.speed*dt,std::max(0.,gap-1.2)));
   }
   gz::sim::World w(world);
   const bool log=logAt<0||now-logAt>=.1;
   for(size_t i=0;i<targets.size();++i){
     auto &t=targets[i];t.s=wrap(t.s+ds[i]);
     auto b=std::upper_bound(route.begin(),route.end(),t.s,
       [](double v,const Point &p){return v<p.s;});
     auto a=b-1;
     const double f=(t.s-a->s)/(b->s-a->s);
     const double x=a->x+f*(b->x-a->x),y=a->y+f*(b->y-a->y);
     const double yaw=std::atan2(b->y-a->y,b->x-a->x);
     auto entity=w.ModelByName(ecm,t.name);
     if(entity==gz::sim::kNullEntity)continue;
     gz::sim::Model(entity).SetWorldPoseCmd(ecm,gz::math::Pose3d(x,y,0,0,0,yaw));
     if(log)truth<<now<<','<<t.name<<','<<t.s<<','<<x<<','<<y<<','<<yaw<<','<<(dt>0?ds[i]/dt:0)<<'\n';
   }
   if(log){logAt=now;truth.flush();}
 }
};
}
GZ_ADD_PLUGIN(tt02::ScriptedTraffic,gz::sim::System,
 tt02::ScriptedTraffic::ISystemConfigure,tt02::ScriptedTraffic::ISystemPreUpdate)
