#include <gz/sim/System.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/plugin/Register.hh>
#include <fstream>
#include <iomanip>
#include <chrono>
#include <set>
namespace tt02 {
class GeometryAudit : public gz::sim::System, public gz::sim::ISystemPostUpdate {
  std::ofstream poses, ids;
  bool inventory=false;
  std::set<std::string> wanted{"base_link","front_left_wheel","front_right_wheel","rear_left_wheel","rear_right_wheel"};
 public:
  void PostUpdate(const gz::sim::UpdateInfo &info,const gz::sim::EntityComponentManager &ecm) override {
    if(info.paused||info.dt<=std::chrono::steady_clock::duration::zero())return;
    if(!inventory){
      ids.open("results/integration/contact_ids.csv");
      ids<<"id,model,link,collision\n";
      ecm.Each<gz::sim::components::Collision,gz::sim::components::Name,gz::sim::components::ParentEntity>(
        [&](const gz::sim::Entity &id,const auto *,const auto *n,const auto *p){
          auto ln=ecm.Component<gz::sim::components::Name>(p->Data());
          auto lp=ecm.Component<gz::sim::components::ParentEntity>(p->Data());
          if(!ln||!lp)return true;
          auto mn=ecm.Component<gz::sim::components::Name>(lp->Data());
          if(mn)ids<<id<<','<<mn->Data()<<','<<ln->Data()<<','<<n->Data()<<'\n';
          return true;
        });
      ids.flush();inventory=true;
      poses.open("results/integration/wheel_geometry.csv");
      poses<<"ns,name,x,y,z,qx,qy,qz,qw\n"<<std::setprecision(17);
    }
    if(info.iterations%10!=0)return;
    auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    ecm.Each<gz::sim::components::Link,gz::sim::components::Name>(
      [&](const gz::sim::Entity &id,const auto *,const auto *n){
        const auto &name=n->Data();
        if(!wanted.count(name) && name.find("_arm_support")==std::string::npos && name.find("_wishbone")==std::string::npos)return true;
        auto p=gz::sim::Link(id).WorldPose(ecm);
        if(p){auto a=p->Pos();auto q=p->Rot();
          poses<<ns<<','<<n->Data()<<','<<a.X()<<','<<a.Y()<<','<<a.Z()<<','<<q.X()<<','<<q.Y()<<','<<q.Z()<<','<<q.W()<<'\n';}
        return true;
      });
    poses.flush();
  }
};
}
GZ_ADD_PLUGIN(tt02::GeometryAudit,gz::sim::System,tt02::GeometryAudit::ISystemPostUpdate)
