#include <gz/sim/System.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/plugin/Register.hh>
#include <chrono>
#include <gz/sim/Link.hh>
#include <fstream>
#include <iomanip>
#include <string>
#include <map>
#include <set>
#include <vector>
#include <cstdio>
#include <cstdint>
#include <stdexcept>
#include <gz/sim/components/World.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Link.hh>
namespace winter {
class ContactAudit : public gz::sim::System, public gz::sim::ISystemPostUpdate, public gz::sim::ISystemPreUpdate {
  std::ofstream motion;
 public:
  void PreUpdate(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &ecm) override {
    ecm.Each<gz::sim::components::Link,gz::sim::components::Name>([&](const gz::sim::Entity &id,const auto *,const auto *name){
      if(name->Data()=="body")gz::sim::Link(id).EnableVelocityChecks(ecm);
      return true;
    });
  }
 private:
  std::ofstream out;
  std::map<gz::sim::Entity,std::string> prior;
  bool written=false, failed=false, initialized=false;
  uint64_t failures=0;
  int64_t first_error_ns=0;
  uint64_t first_error_step=0;
  void Fail(const std::string &reason, uint64_t step, int64_t ns){
    if(!failed){first_error_ns=ns;first_error_step=step;std::remove("results/collision_identity.json");}
    failed=true;++failures;
    std::ofstream file("results/collision_identity_error.txt",std::ios::trunc);
    file<<reason<<"\ncount="<<failures<<"\nfirst_step="<<first_error_step<<"\nfirst_ns="<<first_error_ns<<"\nlast_step="<<step<<"\nlast_ns="<<ns<<"\n";
  }
  void Inventory(const gz::sim::EntityComponentManager &ecm,uint64_t step,int64_t ns){
    if(!initialized){
      initialized=true;
      if(std::ifstream("results/collision_identity.json").good()||std::ifstream("results/collision_identity_error.txt").good()){
        std::rename("results/collision_identity.json","results/collision_identity_stale.json");
        Fail("Preexisting inventory evidence; require fresh directory",step,ns);return;
      }
    }
    std::map<gz::sim::Entity,std::string> current;
    bool valid=true;
    ecm.Each<gz::sim::components::Collision,gz::sim::components::Name,gz::sim::components::ParentEntity>(
      [&](const gz::sim::Entity &id,const auto *,const auto *name,const auto *parent){
        auto link=parent->Data();
        auto lp=ecm.Component<gz::sim::components::ParentEntity>(link);
        if(!lp||!ecm.Component<gz::sim::components::Link>(link)){valid=false;return true;}
        auto model=lp->Data();
        auto mp=ecm.Component<gz::sim::components::ParentEntity>(model);
        if(!mp||!ecm.Component<gz::sim::components::Model>(model)){valid=false;return true;}
        auto world=mp->Data();
        auto wn=ecm.Component<gz::sim::components::Name>(world);
        auto mn=ecm.Component<gz::sim::components::Name>(model);
        auto ln=ecm.Component<gz::sim::components::Name>(link);
        if(!wn||!mn||!ln||!ecm.Component<gz::sim::components::World>(world)){valid=false;return true;}
        current[id]=wn->Data()+"::"+mn->Data()+"::"+ln->Data()+"::"+name->Data();
        return true;
      });
    std::set<std::string> names;
    for(const auto& [id,path]:current)if(!names.insert(path).second||id==0||path.find_first_of("\\\"\n\r\t")!=std::string::npos)valid=false;
    if(!valid||current.empty()|| (written&&current!=prior)){
      if(!failed){
        std::ofstream diag("results/collision_identity_changed.tsv");
        for(const auto& [id,path]:prior)diag<<"prior\t"<<id<<"\t"<<path<<"\n";
        for(const auto& [id,path]:current)diag<<"current\t"<<id<<"\t"<<path<<"\n";
      }
      Fail("Invalid or changed collision inventory",step,ns);return;
    }
    if(failed||written)return;
    std::ofstream file("results/collision_identity.tmp");
    file<<"[\n";bool first=true;
    for(const auto& [id,path]:current){
      if(!first)file<<",\n";first=false;
      file<<"{\"name\":"<<std::quoted(path)<<",\"id\":"<<id<<"}";
    }
    file<<"\n]\n";file.close();
    if(!file||std::rename("results/collision_identity.tmp","results/collision_identity.json")!=0){
      Fail("Inventory write failed",step,ns);return;
    }
    prior=std::move(current);written=true;
  }
 public:
  void PostUpdate(const gz::sim::UpdateInfo &info,
                  const gz::sim::EntityComponentManager &ecm) override {
    if (info.paused || info.dt <= std::chrono::steady_clock::duration::zero()) return;
    if (!out.is_open()) out.open("results/ecs_contacts.log", std::ios::out | std::ios::trunc);
    if (!out) return;
    auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    Inventory(ecm,info.iterations,ns);
    ecm.Each<gz::sim::components::Link,gz::sim::components::Name>(
      [&](const gz::sim::Entity &id,const auto *,const auto *name){
        if(name->Data()!="body")return true;
        if(!motion.is_open())motion.open("results/probe_motion.tsv");
        gz::sim::Link link(id);
        auto pose=link.WorldPose(ecm);
        auto vel=link.WorldLinearVelocity(ecm);
        if(pose&&vel)motion<<std::setprecision(17)<<info.iterations<<" "<<ns<<" "
          <<pose->Pos().X()<<" "<<pose->Pos().Y()<<" "<<pose->Pos().Z()<<" "
          <<vel->X()<<" "<<vel->Y()<<" "<<vel->Z()<<"\n";
        if(info.iterations%100==0)motion.flush();
        return true;
      });
    ecm.Each<gz::sim::components::Collision, gz::sim::components::Name,
             gz::sim::components::ParentEntity>(
      [&](const gz::sim::Entity &id, const auto *, const auto *name, const auto *parent) {
        auto data=ecm.Component<gz::sim::components::ContactSensorData>(id);
        out << "STEP " << info.iterations << " " << ns << " " << id << " "
            << parent->Data() << " " << std::quoted(name->Data()) << " ";
        if (!data) out << "MISSING_COMPONENT\n";
        else {
          // Empty component is observed, NOT certified fresh or collision-free.
          out << "ECS_SNAPSHOT " << data->Data().contact_size() << "\n";
          out << data->Data().DebugString() << "END_SNAPSHOT\n";
        }
        return true;
      });
    if (info.iterations % 100 == 0) out.flush();
  }
};
}
GZ_ADD_PLUGIN(winter::ContactAudit, gz::sim::System, gz::sim::ISystemPostUpdate, gz::sim::ISystemPreUpdate)
