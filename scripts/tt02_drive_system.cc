#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Joint.hh>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/twist.pb.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <mutex>
#include <iostream>
namespace tt02 {
class Drive : public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate {
  gz::sim::Model model{gz::sim::kNullEntity};
  std::array<gz::sim::Entity,6> joints{};
  std::array<const char*,6> names{"front_left_spin","front_right_spin","rear_left_spin","rear_right_spin","front_left_steer","front_right_steer"};
  gz::transport::Node node;
  std::mutex mutex;
  double speed=0, yaw=0;
  unsigned long serial=0, seen=0;
  std::chrono::steady_clock::duration last{};
  bool ready=false;
  std::array<double,2> steerTarget{};
 public:
  void Configure(const gz::sim::Entity &e,const std::shared_ptr<const sdf::Element>&,
     gz::sim::EntityComponentManager &,gz::sim::EventManager &) override {
    model=gz::sim::Model(e);
    node.Subscribe("/hardware/cmd_vel",&Drive::Command,this);
  }
  void Command(const gz::msgs::Twist &msg) {
    std::lock_guard<std::mutex> l(mutex);
    speed=std::isfinite(msg.linear().x())?std::clamp(msg.linear().x(),-1.,1.):0.;
    yaw=std::isfinite(msg.angular().z())?msg.angular().z():0.;
    ++serial;
  }
  void PreUpdate(const gz::sim::UpdateInfo &info,gz::sim::EntityComponentManager &ecm) override {
    if(info.paused) return;
    if(!ready) {
      for(size_t i=0;i<joints.size();++i) {
        joints[i]=model.JointByName(ecm,names[i]);
        if(joints[i]==gz::sim::kNullEntity) return;
        gz::sim::Joint j(joints[i]);
        j.EnableVelocityCheck(ecm); if(i>=4) j.EnablePositionCheck(ecm);
      }
      ready=true;
    }
    double v,w;
    {
      std::lock_guard<std::mutex> l(mutex);
      if(seen!=serial){seen=serial;last=info.simTime;}
      v=speed;w=yaw;
    }
    if(info.simTime-last>std::chrono::milliseconds(500)){v=0;w=0;}
    std::array<double,6> omega{};
    for(size_t i=0;i<joints.size();++i){
      auto q=gz::sim::Joint(joints[i]).Velocity(ecm);
      if(!q||q->empty()||!std::isfinite(q->at(0))) {
        for(auto e:joints)gz::sim::Joint(e).SetForce(ecm,{0.});
        return;
      }
      omega[i]=q->at(0);
    }
    constexpr double radius=.0335, ratio=8.27,L=.257,T=.162;
    double front=(omega[0]+omega[1])/2,rear=(omega[2]+omega[3])/2;
    double mean=(front+rear)/2, error=v-radius*mean;
    double duty=std::clamp((.004*ratio*mean)/7.2+1.8*error,-1.,1.);
    if(std::abs(v)<1e-5) duty=0.;
    double current=std::clamp((7.2*duty-.004*ratio*mean)/.25,-20.,20.);
    double wheel=.004*current*ratio*.85/4;
    double coupling=std::clamp(.04*(front-rear),-.15,.15);
    for(size_t i=0;i<4;++i) gz::sim::Joint(joints[i]).SetForce(ecm,{wheel+(i<2?-1:1)*coupling/2});
    double curvature=std::abs(v)>1e-5?std::clamp(w/v,-std::tan(28*M_PI/180)/L,std::tan(28*M_PI/180)/L):0.;
    for(size_t i=4;i<6;++i){
      gz::sim::Joint j(joints[i]);auto pos=j.Position(ecm);
      if(!pos||pos->empty()) continue;
      double target=std::atan2(L*curvature,1-(i==4?1:-1)*T/2*curvature);
      // Restore the last endurance-passing gains; slew target to avoid abrupt load reversals.
      double maxStep=1.5*std::max(0.,std::chrono::duration<double>(info.dt).count());
      steerTarget[i-4]+=std::clamp(target-steerTarget[i-4],-maxStep,maxStep);
      double force=std::clamp(5*(steerTarget[i-4]-pos->at(0))-.1*omega[i],-1.,1.);
      j.SetForce(ecm,{force});
    }
  }
};
}
GZ_ADD_PLUGIN(tt02::Drive,gz::sim::System,tt02::Drive::ISystemConfigure,tt02::Drive::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(tt02::Drive,"tt02::Drive")
