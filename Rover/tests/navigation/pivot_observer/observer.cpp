// Read-only, test-only world observer. Truth never enters the ROS command path.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <vector>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>

namespace pivot_test {
namespace c = gz::sim::components;
class Observer final : public gz::sim::System, public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate, public gz::sim::ISystemPostUpdate {
  FILE *out_ = nullptr;
  FILE *raw_ = nullptr;
  long lastRawSecond_ = -1;
  struct Item { gz::sim::Entity link, collision; std::string name; };
  std::vector<Item> items_;
public:
  ~Observer() override { if (out_) std::fclose(out_); if (raw_) std::fclose(raw_); }
  void Configure(const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> &,
      gz::sim::EntityComponentManager &, gz::sim::EventManager &) override {
    const char *path = std::getenv("PIVOT_CONTACT_LOG");
    if (!path || !(out_ = std::fopen(path, "wx"))) throw std::runtime_error("Cannot create pivot contact trace");
    raw_ = std::fopen((std::string(path)+".pbtxt").c_str(), "wx");
    if (!raw_) throw std::runtime_error("Cannot create raw contact trace");
    std::fprintf(out_, "stamp,link,x,y,z,qx,qy,qz,qw,contacts,points,min_contact_z,max_depth\n");
  }
  void PreUpdate(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &ecm) override {
    if (items_.empty()) {
      ecm.Each<c::Link, c::Name, c::ParentEntity>([&](const auto &entity,
          const auto *, const auto *name, const auto *parent) {
        const auto *modelName = ecm.Component<c::Name>(parent->Data());
        const auto &text = name->Data();
        const bool wheel = text.size() >= 6 && text.compare(text.size()-6, 6, "_wheel") == 0;
        if (modelName && modelName->Data() == "tracked_rover" && (text == "base_link" || wheel))
          items_.push_back({entity, 0, text});
        return true;
      });
      std::sort(items_.begin(), items_.end(), [](const auto &a, const auto &b) { return a.name < b.name; });
    }
    for (auto &item : items_) {
      if (!ecm.Component<c::WorldPose>(item.link)) ecm.CreateComponent(item.link, c::WorldPose());
      if (!item.collision) {
        ecm.Each<c::Collision, c::ParentEntity>([&](const auto &entity, const auto *, const auto *parent) {
          if (parent->Data() == item.link) {
            item.collision = entity;
            return false;
          }
          return true;
        });
        if (item.collision && !ecm.Component<c::ContactSensorData>(item.collision))
          ecm.CreateComponent(item.collision, c::ContactSensorData());
      }
    }
  }
  void PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm) override {
    if (info.paused) return;
    const auto second = std::chrono::duration_cast<std::chrono::seconds>(info.simTime).count();
    for (const auto &item : items_) {
      const auto pose = gz::sim::worldPose(item.link, ecm);
      const auto &p = pose.Pos(); const auto &q = pose.Rot();
      const auto *data = ecm.Component<c::ContactSensorData>(item.collision);
      if (data && second != lastRawSecond_)
        std::fprintf(raw_, "stamp: %.9f link: %s\n%s\n",
          std::chrono::duration<double>(info.simTime).count(), item.name.c_str(), data->Data().DebugString().c_str());
      int count = 0, points = 0; double z = NAN, depth = 0;
      if (data) for (const auto &contact : data->Data().contact()) {
        ++count;
        for (const auto &point : contact.position()) {
          ++points; z = std::isnan(z) ? point.z() : std::min(z, point.z());
        }
        for (const auto value : contact.depth()) depth = std::max(depth, value);
      }
      std::fprintf(out_, "%.9f,%s,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%d,%d,%.17g,%.17g\n",
        std::chrono::duration<double>(info.simTime).count(), item.name.c_str(),
        p.X(), p.Y(), p.Z(), q.X(), q.Y(), q.Z(), q.W(), count, points, z, depth);
    }
    lastRawSecond_ = second;
  }
};
}
GZ_ADD_PLUGIN(pivot_test::Observer, gz::sim::System, gz::sim::ISystemConfigure,
             gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate)
