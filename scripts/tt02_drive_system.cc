#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Joint.hh>
#include <gz/math/Vector2.hh>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/twist.pb.h>
#include <gz/msgs/double.pb.h>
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
  double speed=0, yaw=0, rawDuty=0.;
  bool directMode=false, allowDirect=false;
  unsigned long serial=0, seen=0;
  std::chrono::steady_clock::duration last{};
  bool ready=false;
  std::array<double,2> steerTarget{},steerIntegral{};
  double speedIntegral=0.;
 public:
  void Configure(const gz::sim::Entity &e,const std::shared_ptr<const sdf::Element>& config,
     gz::sim::EntityComponentManager &,gz::sim::EventManager &) override {
    model=gz::sim::Model(e);
    allowDirect=config->Get<bool>("allow_direct_duty",false).first;
    if(allowDirect)node.Subscribe("/hardware/test_duty",&Drive::Duty,this);
    else node.Subscribe("/hardware/cmd_vel",&Drive::Command,this);
  }
  void Duty(const gz::msgs::Double &msg) {
    std::lock_guard<std::mutex> l(mutex);
    directMode=true;rawDuty=std::isfinite(msg.data())?std::clamp(msg.data(),-1.,1.):0.;
    speed=rawDuty==0.?0.:std::copysign(.3,rawDuty);yaw=0.;++serial;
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
        j.EnableVelocityCheck(ecm); if(i>=4){j.EnablePositionCheck(ecm);j.SetEffortLimits(ecm,{gz::math::Vector2d(-1.5,1.5)});j.SetVelocityLimits(ecm,{gz::math::Vector2d(-2.,2.)});}
      }
      ready=true;
    }
    double v,w,requestedDuty;
    bool raw;
    {
      std::lock_guard<std::mutex> l(mutex);
      if(seen!=serial){seen=serial;last=info.simTime;}
      v=speed;w=yaw;raw=directMode;requestedDuty=rawDuty;
    }
    if(info.simTime-last>std::chrono::milliseconds(500)){v=0;w=0;requestedDuty=0.;}
    std::array<double,6> omega{};
    for(size_t i=0;i<joints.size();++i){
      auto q=gz::sim::Joint(joints[i]).Velocity(ecm);
      if(!q||q->empty()||!std::isfinite(q->at(0))) {
        for(size_t k=0;k<4;++k)gz::sim::Joint(joints[k]).SetForce(ecm,{0.});
        for(size_t k=4;k<6;++k)gz::sim::Joint(joints[k]).SetVelocity(ecm,{0.});
        return;
      }
      omega[i]=q->at(0);
    }
    constexpr double radius=.0335, ratio=8.27,L=.257,T=.162;
    double front=(omega[0]+omega[1])/2,rear=(omega[2]+omega[3])/2;
    double mean=(front+rear)/2, error=v-radius*rear;
    const double dt=std::max(0.,std::chrono::duration<double>(info.dt).count());
    if(std::abs(v)<1e-5) speedIntegral=0.;
    else speedIntegral=std::clamp(speedIntegral+error*dt,-.45,.45);
    double duty=std::clamp((.004*ratio*mean)/7.2+2.4*error+1.6*speedIntegral,-1.,1.);
    if(raw){duty=requestedDuty;speedIntegral=0.;}
    if(std::abs(v)<1e-5) duty=0.;
    double current=std::clamp((7.2*duty-.004*ratio*mean)/.25,-20.,20.);
    double wheel=.004*current*ratio*.85/4;
    double coupling=std::clamp(.04*(front-rear),-.15,.15);
    double curvature=std::abs(v)>1e-5?std::clamp(w/v,-std::tan(28*M_PI/180)/L,std::tan(28*M_PI/180)/L):0.;
    // Limited-slip approximation: redistribute available axle torque using
    // expected inner/outer rolling speeds. No forced joint velocity.
    for(size_t axle=0;axle<2;++axle){
      size_t i=2*axle;
      double left=1-T*curvature/2,right=1+T*curvature/2;
      if(axle==0){left=std::hypot(left,L*curvature);right=std::hypot(right,L*curvature);}
      const double axleTorque=2*wheel+(axle==0?-coupling:coupling);
      const double differentialError=(v/radius)*(left-right)-(omega[i]-omega[i+1]);
      const double bias=std::abs(v)>1e-5?std::clamp(.012*differentialError,-.45*std::abs(axleTorque),.45*std::abs(axleTorque)):0.;
      gz::sim::Joint(joints[i]).SetForce(ecm,{axleTorque/2+bias});
      gz::sim::Joint(joints[i+1]).SetForce(ecm,{axleTorque/2-bias});
    }
    for(size_t i=4;i<6;++i){
      gz::sim::Joint j(joints[i]);auto pos=j.Position(ecm);
      if(!pos||pos->empty()) continue;
      double target=std::atan2(L*curvature,1-(i==4?1:-1)*T/2*curvature);
      // Reduced servo model: physical engine computes steering effort;
      // wheel drive still uses torque commands. No joint state reset.
      const double maxStep=1.5*dt;
      steerTarget[i-4]+=std::clamp(target-steerTarget[i-4],-maxStep,maxStep);
      const double e=steerTarget[i-4]-pos->at(0);
      if(!std::isfinite(e)){steerIntegral[i-4]=0.;j.SetVelocity(ecm,{0.});continue;}
      // Integrate bounded tracking error to compensate persistent load.
      if(std::abs(target)<1e-5 || steerIntegral[i-4]*e<0)steerIntegral[i-4]=0.;
      else steerIntegral[i-4]=std::clamp(steerIntegral[i-4]+e*dt,-.20,.20);
      j.SetVelocity(ecm,{std::clamp(16*e+5*steerIntegral[i-4],-2.,2.)});
    }
  }
};
}
GZ_ADD_PLUGIN(tt02::Drive,gz::sim::System,tt02::Drive::ISystemConfigure,tt02::Drive::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(tt02::Drive,"tt02::Drive")
