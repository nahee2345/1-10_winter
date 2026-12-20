// Scripted simulator-only targets, separate guide routes, no ROS.
#include <chrono>
#include <fstream>
#include <iostream>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/World.hh>
#include <gz/sim/Util.hh>
#include <memory>
#include <gz/math/Pose3.hh>
#include <mutex>
#include <map>
#include <functional>
#include <gz/transport/Node.hh>
#include <gz/msgs/laserscan.pb.h>
#include "traffic_overtake.hh"
namespace tt02 {
class ScriptedTraffic : public gz::sim::System,
 public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate {
 std::vector<Target> targets;
 struct SpeedProfile {double initial,hold,ramp,cruise;};
 std::vector<SpeedProfile> profiles;
 gz::sim::Entity world{gz::sim::kNullEntity};
 struct Scan {
   double stamp=-1.,angle=0.,step=0.;
   bool valid=false;
   std::vector<double> ranges;
 };
 std::mutex scanMutex;
 std::map<std::string,Scan> scans;
 gz::transport::Node node;
 std::vector<double> scanStamp,gaps,command,scanAge;
 std::vector<bool> valid;
 std::ofstream truth, lidarTruth, maneuverTruth;
 std::unique_ptr<FleetOvertake> overtake;
 std::vector<double> actual;
 std::optional<ExternalCar> previousEgo;
 double previousEgoTime=-1.;
 double last=-1,logAt=-1,start=-1;
 bool released=true;
 std::string startFile;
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
   if(targets.empty()||targets.size()>10)throw std::runtime_error("expected one to ten targets");
   advance_fleet(targets,0.);
   actual.assign(targets.size(),0.);
   if(cfg->HasElement("fleet_overtake")&&cfg->Get<bool>("fleet_overtake")){
     std::vector<Route> lanes;
     for(auto g=copy->GetElement("guide_route");g;g=g->GetNextElement("guide_route"))
       lanes.push_back(Route::read(g->Get<std::string>()));
     overtake=std::make_unique<FleetOvertake>(std::move(lanes),targets);
   }
   scanStamp.assign(targets.size(),-1.);gaps.assign(targets.size(),0.);
   command.assign(targets.size(),0.);scanAge.assign(targets.size(),-1.);
   valid.assign(targets.size(),false);
   for(const auto &t:targets){
     const auto name=t.name;
     std::function<void(const gz::msgs::LaserScan&)> cb=[this,name](const gz::msgs::LaserScan &msg){
       Scan s; s.stamp=msg.header().stamp().sec()+msg.header().stamp().nsec()*1e-9;
       s.angle=msg.angle_min();s.step=msg.angle_step();
       s.ranges.assign(msg.ranges().begin(),msg.ranges().end());
       s.valid=msg.has_header()&&msg.header().has_stamp()&&msg.count()==500&&s.ranges.size()==500&&std::isfinite(s.angle)&&std::isfinite(s.step)&&s.step>0.
           &&std::none_of(s.ranges.begin(),s.ranges.end(),[](double r){return std::isnan(r)||r<0.;});
       std::lock_guard<std::mutex> lock(scanMutex);scans[name]=std::move(s);
     };
     if(!node.Subscribe("/traffic/"+name+"/scan",cb))
       throw std::runtime_error("traffic lidar subscription failed: "+name);
   }
   truth.open(cfg->Get<std::string>("truth"));
   if(!truth)throw std::runtime_error("cannot open truth");
   truth<<"sim_s,name,station_m,x,y,yaw_rad,speed_mps,center_station_m\n";
   auto path=cfg->Get<std::string>("truth");
   if(targets.size()==10){
     released=false;startFile=path+".start";
     std::cerr<<"TRAFFIC_WAIT_EGO_READY "<<startFile<<std::endl;
   }
   lidarTruth.open(path+".lidar.csv");
   if(!lidarTruth)throw std::runtime_error("cannot open lidar truth");
   lidarTruth<<"sim_s,name,scan_valid,scan_age_s,gap_m,nominal_mps,lidar_cap_mps,actual_mps\n";
   if(overtake){
     maneuverTruth.open(path+".overtake.csv");
     if(!maneuverTruth)throw std::runtime_error("cannot open overtake truth");
     maneuverTruth<<"sim_s,name,home,lane,goal,changing,returning,changes,returns,passes\n";
   }
 }
 void PreUpdate(const gz::sim::UpdateInfo &info,gz::sim::EntityComponentManager &ecm) override {
   if(info.paused||targets.empty())return;
   const double now=std::chrono::duration<double>(info.simTime).count();
   if(last>=0&&now<last){if(overtake)overtake->reset(targets);for(auto &t:targets)t.s=t.initial;std::fill(actual.begin(),actual.end(),0.);previousEgo.reset();previousEgoTime=-1.;last=-1;logAt=-1;start=-1;std::fill(scanStamp.begin(),scanStamp.end(),-1.);std::fill(valid.begin(),valid.end(),false);std::fill(command.begin(),command.end(),0.);std::lock_guard<std::mutex> lock(scanMutex);scans.clear();}
   if(last>=0&&now-last<.01)return;
   double dt=last<0?0.:now-last;last=now;
   // Keep grid poses and sensor logging live while waiting; do not accumulate
   // movement time or advance speed profiles before ego control is ready.
   if(!released && std::ifstream(startFile).good()){
     released=true;start=now;dt=0.;
     std::cerr<<"TRAFFIC_RELEASED sim_s="<<now<<std::endl;
   }
   if(!released)dt=0.;
   if(released&&start<0)start=now;
   std::vector<double> total(targets.size()),nominal(targets.size()),cap(targets.size());
   std::optional<ExternalCar> ego;
   gz::sim::World w(world);
   if(overtake){
     auto entity=w.ModelByName(ecm,"tt02_bumperless");
     if(entity!=gz::sim::kNullEntity){
       auto pose=gz::sim::worldPose(entity,ecm);
       ego=ExternalCar{Pose{pose.Pos().X(),pose.Pos().Y(),pose.Rot().Yaw(),0.}};
       if(previousEgo&&now>previousEgoTime){
         ego->vx=(ego->pose.x-previousEgo->pose.x)/(now-previousEgoTime);
         ego->vy=(ego->pose.y-previousEgo->pose.y)/(now-previousEgoTime);
       }
       previousEgo=ego;previousEgoTime=now;
     }
   }
   for(size_t i=0;i<targets.size();++i){
     Scan scan;
     {std::lock_guard<std::mutex> lock(scanMutex);
      auto it=scans.find(targets[i].name);if(it!=scans.end())scan=it->second;}
     bool newScan=scan.stamp!=scanStamp[i]||scan.valid!=valid[i];
     if(newScan){
       scanStamp[i]=scan.stamp;valid[i]=scan.valid;
       gaps[i]=scan.valid?scan_gap(targets[i],scan.ranges,scan.angle,scan.step):0.;
     }
     scanAge[i]=now-scanStamp[i];
     if(released&&overtake&&newScan&&now-start>2.&&ego){
       const auto &p=profiles[i];double elapsed=now-start;
       const double f=p.ramp>0.?std::clamp((elapsed-p.hold)/p.ramp,0.,1.):1.;
       double desired=p.initial+(p.cruise-p.initial)*f;
       bool fresh=valid[i]&&scanAge[i]>=-.02&&scanAge[i]<=.25;
       double limit=follow_cap(desired,gaps[i],scanAge[i],valid[i]);
       if(overtake->try_change(targets,i,now,desired,gaps[i],limit,fresh,actual,ego))
         gaps[i]=scan_gap(targets[i],scan.ranges,scan.angle,scan.step);
     }
   }
   // Subdivide even if the simulation advances by an unusually large step.
   for(double rem=dt;rem>1e-9;){
     double step=std::min(rem,.01);rem-=step;
     const double elapsed=std::max(0.,now-rem-start);
     for(size_t i=0;i<targets.size();++i){
       const auto &p=profiles[i];
       const double f=p.ramp>0.?std::clamp((elapsed-p.hold)/p.ramp,0.,1.):1.;
       nominal[i]=p.initial+(p.cruise-p.initial)*f;
       cap[i]=follow_cap(nominal[i],gaps[i],scanAge[i],valid[i]);
       // Slow immediately when required, but recover speed gradually.
       command[i]=std::min(cap[i],command[i]+1.2*step);
       targets[i].speed=command[i];
       if(overtake&&ego&&overtake->active(i)){
         auto q=ego->pose;q.x+=ego->vx*step;q.y+=ego->vy*step;
         if(overlap(targets[i].route.at(targets[i].s+command[i]*step),q,.025))
           targets[i].speed=0.;
       }
     }
     auto ds=advance_fleet(targets,step);
     for(size_t i=0;i<targets.size();++i){auto &t=targets[i];t.s=Route::wrap(t.s+ds[i],t.route.length());total[i]+=ds[i];}
   }
   for(size_t i=0;i<targets.size();++i){
     actual[i]=dt>0?total[i]/dt:0.;
     if(overtake)overtake->finish(targets,i,now);
   }
   const bool log=logAt<0||now-logAt>=.1;
   for(size_t i=0;i<targets.size();++i){
     auto &t=targets[i];auto p=t.route.at(t.s);
     auto entity=w.ModelByName(ecm,t.name);
     if(entity==gz::sim::kNullEntity)continue;
     gz::sim::Model(entity).SetWorldPoseCmd(ecm,gz::math::Pose3d(p.x,p.y,0,0,0,p.yaw));
     if(log)lidarTruth<<now<<','<<t.name<<','<<(valid[i]&&scanAge[i]>=-.02&&scanAge[i]<=.35)<<','<<scanAge[i]<<','<<gaps[i]<<','<<nominal[i]<<','<<cap[i]<<','<<(dt>0?total[i]/dt:0)<<'\n';
     if(log&&overtake){
       const auto &m=overtake->state(i);
       maneuverTruth<<now<<','<<t.name<<','<<m.home<<','<<m.lane<<','<<m.goal<<','<<m.changing<<','<<m.returning<<','<<m.changes<<','<<m.returns<<','<<m.passes<<'\n';
     }
     if(log)truth<<now<<','<<t.name<<','<<t.s<<','<<p.x<<','<<p.y<<','<<p.yaw<<','<<(dt>0?total[i]/dt:0)<<','<<p.c<<'\n';
   }
   if(log){logAt=now;truth.flush();lidarTruth.flush();if(overtake)maneuverTruth.flush();}
 }
};
}
GZ_ADD_PLUGIN(tt02::ScriptedTraffic,gz::sim::System,
 tt02::ScriptedTraffic::ISystemConfigure,tt02::ScriptedTraffic::ISystemPreUpdate)

