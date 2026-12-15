// Scripted simulator-only targets, separate guide routes, no ROS.
#include <chrono>
#include <fstream>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/World.hh>
#include <gz/math/Pose3.hh>
#include "traffic_scheduler.hh"
namespace tt02 {
class ScriptedTraffic : public gz::sim::System,
 public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate {
 std::vector<Target> targets;
 struct SpeedProfile {double initial,hold,ramp,cruise;};
 std::vector<SpeedProfile> profiles;
 gz::sim::Entity world{gz::sim::kNullEntity};
 std::ofstream truth;
 double last=-1,logAt=-1,start=-1;
 public:
 void Configure(const gz::sim::Entity &e,const std::shared_ptr<const sdf::Element> &cfg,
   gz::sim::EntityComponentManager &,gz::sim::EventManager &) override {
   world=e;auto copy=cfg->Clone();
   for(auto t=copy->GetElement("target");t;t=t->GetNextElement("target")){
     auto route=Route::read(t->Get<std::string>("route"));
     auto s=t->Get<double>("offset"),speed=t->Get<double>("speed");
     if(s<0||s>=route.length()||speed<=0||speed>3.5)throw std::runtime_error("invalid target");
     targets.push_back({t->Get<std::string>("name"),std::move(route),s,s,speed});
     SpeedProfile profile{speed,0.,0.,speed};
     if(t->HasElement("fast_hold_s")||t->HasElement("slowdown_s")||t->HasElement("cruise_speed")){
       profile.hold=t->Get<double>("fast_hold_s");
       profile.ramp=t->Get<double>("slowdown_s");
       profile.cruise=t->Get<double>("cruise_speed");
       if(!std::isfinite(profile.hold)||!std::isfinite(profile.ramp)||!std::isfinite(profile.cruise)||
          profile.hold<0||profile.ramp<=0||profile.cruise<=0||profile.cruise>speed)
         throw std::runtime_error("invalid scripted speed profile");
     }
     profiles.push_back(profile);
   }
   if(targets.empty()||targets.size()>3)throw std::runtime_error("expected one to three targets");
   if(targets.size()>1)advance_traffic(targets,0.);
   truth.open(cfg->Get<std::string>("truth"));
   if(!truth)throw std::runtime_error("cannot open truth");
   truth<<"sim_s,name,station_m,x,y,yaw_rad,speed_mps,center_station_m\n";
 }
 void PreUpdate(const gz::sim::UpdateInfo &info,gz::sim::EntityComponentManager &ecm) override {
   if(info.paused||targets.empty())return;
   const double now=std::chrono::duration<double>(info.simTime).count();
   if(last>=0&&now<last){for(auto &t:targets)t.s=t.initial;last=-1;logAt=-1;start=-1;}
   if(last>=0&&now-last<.01)return;
   const double dt=last<0?0.:now-last;last=now;
   if(start<0)start=now;
   std::array<double,3> total{};
   // Subdivide even if the simulation advances by an unusually large step.
   for(double rem=dt;rem>1e-9;){
     double step=std::min(rem,.01);rem-=step;
     const double elapsed=std::max(0.,now-rem-start);
     for(size_t i=0;i<targets.size();++i){
       const auto &p=profiles[i];
       const double f=p.ramp>0.?std::clamp((elapsed-p.hold)/p.ramp,0.,1.):1.;
       targets[i].speed=p.initial+(p.cruise-p.initial)*f;
     }
     auto ds=targets.size()==1 ? std::array<double,3>{targets[0].speed*step,0.,0.} : advance_traffic(targets,step);
     for(size_t i=0;i<targets.size();++i){auto &t=targets[i];t.s=Route::wrap(t.s+ds[i],t.route.length());total[i]+=ds[i];}
   }
   gz::sim::World w(world);const bool log=logAt<0||now-logAt>=.1;
   for(size_t i=0;i<targets.size();++i){
     auto &t=targets[i];auto p=t.route.at(t.s);
     auto entity=w.ModelByName(ecm,t.name);
     if(entity==gz::sim::kNullEntity)continue;
     gz::sim::Model(entity).SetWorldPoseCmd(ecm,gz::math::Pose3d(p.x,p.y,0,0,0,p.yaw));
     if(log)truth<<now<<','<<t.name<<','<<t.s<<','<<p.x<<','<<p.y<<','<<p.yaw<<','<<(dt>0?total[i]/dt:0)<<','<<p.c<<'\n';
   }
   if(log){logAt=now;truth.flush();}
 }
};
}
GZ_ADD_PLUGIN(tt02::ScriptedTraffic,gz::sim::System,
 tt02::ScriptedTraffic::ISystemConfigure,tt02::ScriptedTraffic::ISystemPreUpdate)
