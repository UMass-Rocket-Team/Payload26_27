#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>

namespace rover_control {
// Body-frame speed request: metres/second forward and radians/second left yaw.
struct MotionCommand {
  double linear{0.0};
  double angular{0.0};
};

struct Bounds {
  double min, max;
  void validate() const {
    if (!std::isfinite(min) || !std::isfinite(max) || min >= 0 || max <= 0)
      throw std::invalid_argument("bounds must be finite and min < 0 < max");
  }
  double clamp(double value) const { return std::clamp(value, min, max); }
};

// these limits are fallback values
// real values will replace these by what's set in the yaml file
// change the yaml file to change rover limits
struct Limits {
  Bounds linear_velocity{-0.30, 0.30};
  Bounds angular_velocity{-0.75, 0.75};
  Bounds linear_acceleration{-0.30, 0.30};
  Bounds angular_acceleration{-0.75, 0.75};
  double source_timeout{0.25};
  double publish_rate{20.0};
  double controller_timeout{0.50};
  void validate() const {
    try {
      linear_velocity.validate();
    } catch (const std::invalid_argument& error) {
      throw std::invalid_argument(std::string("Invalid linear_velocity: ") + error.what());
    }
    try {
      angular_velocity.validate();
    } catch (const std::invalid_argument& error) {
      throw std::invalid_argument(std::string("Invalid angular_velocity: ") + error.what());
    }
    try {
      linear_acceleration.validate();
    } catch (const std::invalid_argument& error) {
      throw std::invalid_argument(std::string("Invalid linear_acceleration: ") + error.what());
    }
    try {
      angular_acceleration.validate();
    } catch (const std::invalid_argument& error) {
      throw std::invalid_argument(std::string("Invalid angular_acceleration: ") + error.what());
    }
    for (double value : {source_timeout, publish_rate, controller_timeout})
      if (!std::isfinite(value) || value <= 0)
        throw std::invalid_argument("rates and timeouts must be finite and positive");
    if (1.0 / publish_rate >= controller_timeout)
      throw std::invalid_argument("gateway period must be shorter than drivetrain timeout");
  }
};

inline bool valid_motion(MotionCommand value, const std::array<double, 4>& unused) {
  if (!std::isfinite(value.linear) || !std::isfinite(value.angular)) return false;
  for (double axis : unused)
    if (!std::isfinite(axis) || axis != 0.0) return false;
  return true;
}

inline double approach(double previous, double target, Bounds velocity, Bounds acceleration,
                       double dt) {
  // Clamp the target speed, then limit how much the previous command can change
  // during dt seconds. Signed acceleration bounds handle speeding up and braking.
  return velocity.clamp(previous + std::clamp(velocity.clamp(target) - previous,
                                              acceleration.min * dt, acceleration.max * dt));
}

// Retains the last commanded output, not a measurement of the rover's speed.
// All timestamps passed here are monotonic seconds, never ROS simulation time.
class MotionLimiter {
 public:
  explicit MotionLimiter(Limits limits = {}) : limits_(limits) { limits_.validate(); }
  bool receive(MotionCommand request, const std::array<double, 4>& unused, double now,
               bool valid_header = true) {
    if (!std::isfinite(now) || !valid_header || !valid_motion(request, unused)) {
      invalidate();
      return false;
    }
    target_ = {limits_.linear_velocity.clamp(request.linear),
               limits_.angular_velocity.clamp(request.angular)};
    receipt_ = now;
    return true;
  }
  void invalidate() {
    // Forget the target without abruptly clearing output_; tick() ramps it down.
    target_ = {};
    receipt_.reset();
  }
  bool fresh(double now) const {
    return receipt_ && now >= *receipt_ && now - *receipt_ < limits_.source_timeout;
  }
  MotionCommand tick(double now) {
    if (!std::isfinite(now)) {
      invalidate();
      return output_;
    }
    double dt = previous_tick_ ? now - *previous_tick_ : 0.0;
    if (dt < 0) invalidate();
    previous_tick_ = now;
    // Never catch up more than two nominal periods after a scheduler stall.
    dt = std::clamp(dt, 0.0, 2.0 / limits_.publish_rate);
    // An expired request changes the target to zero; output still follows the
    // same acceleration limits, so a timeout starts a gradual stop.
    const auto target = fresh(now) ? target_ : MotionCommand{};
    output_ = {approach(output_.linear, target.linear, limits_.linear_velocity,
                        limits_.linear_acceleration, dt),
               approach(output_.angular, target.angular, limits_.angular_velocity,
                        limits_.angular_acceleration, dt)};
    return output_;
  }

 private:
  Limits limits_;
  MotionCommand target_{}, output_{};
  // optional means a timestamp may be absent, e.g. before the first request/tick.
  std::optional<double> receipt_, previous_tick_;
};
}  // namespace rover_control
