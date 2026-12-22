// Opt-in kinematic actuator lag. Uncalibrated; no electrical/torque model.
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include "response_state.hpp"

namespace rover_sim_response {
namespace c = gz::sim::components;
class FirstOrderVelocity final : public gz::sim::System,
    public gz::sim::ISystemConfigure, public gz::sim::ISystemConfigurePriority,
    public gz::sim::ISystemPreUpdate {
  std::array<gz::sim::Entity, 2> driven_{};
  std::array<ResponseState, 2> response_{};
  double tau_ = 0;
  int order_ = 1;
  FILE *trace_ = nullptr;
public:
  ~FirstOrderVelocity() override { if (trace_) std::fclose(trace_); }
  // Stock gz_ros2_control is priority 0. Run after its PreUpdate write and
  // before Physics::Update, independent of dynamic model/plugin load order.
  gz::sim::System::PriorityType ConfigurePriority() override { return 100; }
  void Configure(const gz::sim::Entity &model, const std::shared_ptr<const sdf::Element> &sdf,
      gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override {
    tau_ = sdf->Get<double>("response_tau_s");
    order_ = sdf->Get<int>("response_order", 1).first;
    if (!std::isfinite(tau_) || tau_ < 0)
      throw std::invalid_argument("response_tau_s must be finite and nonnegative");
    if (order_ != 1 && order_ != 2)
      throw std::invalid_argument("response_order must be 1 or 2");
    driven_ = {ecm.EntityByComponents(c::Joint(), c::Name("left_wheel_joint"), c::ParentEntity(model)),
               ecm.EntityByComponents(c::Joint(), c::Name("right_wheel_joint"), c::ParentEntity(model))};
    if (!driven_[0] || !driven_[1]) throw std::runtime_error("Driven joints not found in model");
    if (const char *path = std::getenv("MOTOR_RESPONSE_WRITE_LOG")) {
      trace_ = std::fopen(path, "wx");
      if (!trace_) throw std::runtime_error("Cannot create actuator trace");
      std::fprintf(trace_, "stamp,dt,left_target,right_target,left_applied,right_applied,left_stage,right_stage\n");
    }
  }
  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override {
    if (info.paused) return;
    if (info.dt < std::chrono::steady_clock::duration::zero()) {
      response_.fill(ResponseState{}); return;
    }
    const double dt = std::chrono::duration<double>(info.dt).count();
    if (dt == 0) return;
    std::array<gz::sim::components::JointVelocityCmd *, 2> commands{};
    for (size_t i = 0; i < driven_.size(); ++i) {
      commands[i] = ecm.Component<c::JointVelocityCmd>(driven_[i]);
      if (!commands[i] || commands[i]->Data().size() != 1) return;  // hardware not loaded yet
    }
    std::array<double, 2> target{};
    for (size_t i = 0; i < driven_.size(); ++i) {
      target[i] = commands[i]->Data()[0];  // refreshed by STOCK write on this physics step
      if (!std::isfinite(target[i])) throw std::runtime_error("Nonfinite stock velocity target");
      // tau=0 instruments stock without changing its component values.
      response_[i].update(target[i], dt, tau_, order_);
      commands[i]->Data()[0] = response_[i].output;
    }
    if (trace_) std::fprintf(trace_, "%.9f,%.9f,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
      std::chrono::duration<double>(info.simTime).count(), dt,
      target[0], target[1], response_[0].output, response_[1].output,
      response_[0].stage, response_[1].stage);
  }
};
}
GZ_ADD_PLUGIN(rover_sim_response::FirstOrderVelocity, gz::sim::System,
    gz::sim::ISystemConfigure, gz::sim::ISystemConfigurePriority, gz::sim::ISystemPreUpdate)
