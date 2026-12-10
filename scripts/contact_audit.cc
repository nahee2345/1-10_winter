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
namespace winter {
class ContactAudit : public gz::sim::System, public gz::sim::ISystemPostUpdate {
  std::ofstream out;
 public:
  void PostUpdate(const gz::sim::UpdateInfo &info,
                  const gz::sim::EntityComponentManager &ecm) override {
    if (info.paused || info.dt <= std::chrono::steady_clock::duration::zero()) return;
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
