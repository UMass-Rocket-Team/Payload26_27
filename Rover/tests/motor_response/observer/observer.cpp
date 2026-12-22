// Passive TEST ONLY. Request feedback components; never issue motion commands.
#include <array>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Imu.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/LinearAcceleration.hh>

namespace motor_response {
namespace c = gz::sim::components;
class Observer final : public gz::sim::System, public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate, public gz::sim::ISystemPostUpdate {
  FILE *out_ = nullptr;
  gz::sim::Entity base_ = 0, imu_ = 0;
  std::array<gz::sim::Entity, 4> wheels_{};
public:
  ~Observer() override { if (out_) std::fclose(out_); }
  void Configure(const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> &,
      gz::sim::EntityComponentManager &, gz::sim::EventManager &) override {
    const char *path = std::getenv("MOTOR_RESPONSE_PHYSICS_LOG");
    if (!path || !(out_ = std::fopen(path, "wx")))
      throw std::runtime_error("Cannot create passive physics trace");
    std::fprintf(out_, "stamp,dt,x,y,z,qx,qy,qz,qw,imu_ax,imu_ay,imu_az,iqx,iqy,iqz,iqw,left_v,right_v,left_rear_v,right_rear_v,left_cmd,right_cmd\n");
  }
  void PreUpdate(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &ecm) override {
    if (!base_) base_ = ecm.EntityByComponents(c::Link(), c::Name("base_link"));
    if (!imu_) ecm.Each<c::Imu>([&](const auto &e, const auto *) { imu_ = e; return false; });
    const std::array<const char *, 4> names = {"left_wheel_joint", "right_wheel_joint",
        "left_rear_wheel_joint", "right_rear_wheel_joint"};
    for (size_t i = 0; i < names.size(); ++i) if (!wheels_[i]) {
      wheels_[i] = ecm.EntityByComponents(c::Joint(), c::Name(names[i]));
      if (wheels_[i] && !ecm.Component<c::JointVelocity>(wheels_[i]))
        ecm.CreateComponent(wheels_[i], c::JointVelocity());
    }
  }
  void PostUpdate(const gz::sim::UpdateInfo &info,
      const gz::sim::EntityComponentManager &ecm) override {
    if (info.paused || !base_ || !imu_) return;
    const auto *a = ecm.Component<c::LinearAcceleration>(imu_);
    if (!a) return;
    const auto pose = gz::sim::worldPose(base_, ecm);
    const auto iq = gz::sim::worldPose(imu_, ecm).Rot();
    const auto p = pose.Pos(); const auto q = pose.Rot();
    std::fprintf(out_, "%.9f,%.9f,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g",
      std::chrono::duration<double>(info.simTime).count(), std::chrono::duration<double>(info.dt).count(),
      p.X(), p.Y(), p.Z(), q.X(), q.Y(), q.Z(), q.W(),
      a->Data().X(), a->Data().Y(), a->Data().Z(), iq.X(), iq.Y(), iq.Z(), iq.W());
    for (const auto wheel : wheels_) {
      const auto *v = ecm.Component<c::JointVelocity>(wheel);
      std::fprintf(out_, ",%.17g", v && !v->Data().empty() ? v->Data()[0] : NAN);
    }
    for (size_t i = 0; i < 2; ++i) {
      const auto *v = ecm.Component<c::JointVelocityCmd>(wheels_[i]);
      std::fprintf(out_, ",%.17g", v && !v->Data().empty() ? v->Data()[0] : NAN);
    }
    std::fprintf(out_, "\n");
  }
};
}
GZ_ADD_PLUGIN(motor_response::Observer, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate)
