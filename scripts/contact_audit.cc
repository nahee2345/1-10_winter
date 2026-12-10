#include <gz/sim/System.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/plugin/Register.hh>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <string>
#include <map>
#include <set>
#include <vector>
#include <cstdio>
#include <stdexcept>
#include <gz/sim/components/World.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Link.hh>
namespace winter {
class ContactAudit : public gz::sim::System, public gz::sim::ISystemPostUpdate {
  std::ofstream out;
  std::map<gz::sim::Entity,std::string> prior;
  bool written=false;
  void Inventory(const gz::sim::EntityComponentManager &ecm){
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
    if(!valid||current.empty()){
      std::ofstream("results/collision_identity_error.txt",std::ios::app)<<"Invalid hierarchy or empty inventory\n";
      std::remove("results/collision_identity.json");written=false;return;
    }
    if(written&&current==prior)return;
    // A changed inventory must not silently replace IDs used by earlier samples.
    if(written){
      std::ofstream("results/collision_identity_error.txt",std::ios::app)<<"Collision inventory changed during run\n";
      std::remove("results/collision_identity.json");return;
    }
    std::ofstream file("results/collision_identity.tmp");
    file<<"[\n";bool first=true;
    for(const auto& [id,path]:current){
      if(!first)file<<",\n";first=false;
      file<<"{\"name\":"<<std::quoted(path)<<",\"id\":"<<id<<"}";
    }
    file<<"\n]\n";file.close();
    if(!file||std::rename("results/collision_identity.tmp","results/collision_identity.json")!=0){
      std::ofstream("results/collision_identity_error.txt")<<"Inventory write failed\n";return;
    }
    prior=std::move(current);written=true;
  }
 public:
  void PostUpdate(const gz::sim::UpdateInfo &info,
                  const gz::sim::EntityComponentManager &ecm) override {
    if (info.paused || info.dt <= std::chrono::steady_clock::duration::zero()) return;
    Inventory(ecm);
    if (!out.is_open()) out.open("results/ecs_contacts.log", std::ios::out | std::ios::trunc);
    if (!out) return;
    auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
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
GZ_ADD_PLUGIN(winter::ContactAudit, gz::sim::System, gz::sim::ISystemPostUpdate)
