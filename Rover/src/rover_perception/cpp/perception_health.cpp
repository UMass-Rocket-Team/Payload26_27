#include "rover_perception/perception_health.hpp"
#include <cmath>
#include <stdexcept>

namespace rover_perception {
double Health::steady() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
Health::Health(std::string name, double warning, double unavailable, std::function<double()> clock)
    : name_(std::move(name)), time_(std::move(clock)), warning_(warning), unavailable_(unavailable), started_(time_()) {
  if (!std::isfinite(warning) || !std::isfinite(unavailable) || warning <= 0 || unavailable <= warning)
    throw std::invalid_argument("Health requires 0 < warning < unavailable seconds");
  require("clock_progress");
}
void Health::require(const std::string &stage) { stages_.emplace(stage, 0); }
void Health::seen(const std::string &stage) { stages_[stage] = time_(); }
void Health::seen_age(const std::string &stage, double age) {
  if (std::isfinite(age) && age >= 0) stages_[stage] = time_()-age;
}
double Health::age(const std::string &stage) const {
  const auto found = stages_.find(stage);
  return found == stages_.end() || found->second == 0 ? INFINITY : time_()-found->second;
}
void Health::fault(const std::string &reason) {
  if (fault_.empty()) fault_since_ = time_();
  fault_ = reason;
}
void Health::recovered() { fault_.clear(); fault_since_ = 0; }
void Health::clock(std::int64_t ros_ns) {
  if (ros_ns < last_ros_) rewind();
  if (ros_ns > last_ros_ && ros_ns > 0) seen("clock_progress");
  last_ros_ = ros_ns;
}
diagnostic_msgs::msg::DiagnosticStatus Health::status() const {
  diagnostic_msgs::msg::DiagnosticStatus s;
  s.name = name_; s.hardware_id = "rover_perception";
  std::string state = "HEALTHY", reason = "fresh_valid_data";
  int severity = 0;
  auto consider = [&](int candidate, const std::string &why) {
    if (candidate > severity) { severity = candidate; reason = why; }
  };
  for (const auto &[stage, when] : stages_) {
    const auto seconds = when == 0 ? time_()-started_ : time_()-when;
    consider(seconds >= unavailable_ ? 3 : seconds >= warning_ ? 2 : when == 0 ? 1 : 0,
      (when == 0 ? "waiting_for_" : "stale_")+stage);
    s.values.push_back(diagnostic_msgs::msg::KeyValue().set__key(stage+"_age_sec").set__value(
      when == 0 ? "never" : std::to_string(seconds)));
  }
  if (!fault_.empty()) consider(time_()-fault_since_ >= unavailable_ ? 3 : 2, fault_);
  if (rewound_) { severity = 3; reason = "clock_rewound_restart_full_bringup"; }
  if (severity == 1) state = "STARTING";
  if (severity == 2) state = "DEGRADED";
  if (severity == 3) state = "UNAVAILABLE";
  s.level = severity == 3 ? s.ERROR : severity ? s.WARN : s.OK;
  s.message = reason;
  s.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("fault_reason").set__value(fault_));
  s.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("state").set__value(state));
  s.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("clearing_enabled").set__value("false"));
  s.values.push_back(diagnostic_msgs::msg::KeyValue().set__key("health_scope").set__value(
    "data_liveness_and_validity_only; sparse_scan_fixed_plane_and_stopping_limits_remain"));
  for (const auto &[key, value] : values)
    s.values.push_back(diagnostic_msgs::msg::KeyValue().set__key(key).set__value(value));
  return s;
}
void HealthOutput::publish(const diagnostic_msgs::msg::DiagnosticStatus &s, const rclcpp::Time &now) {
  std::string state;
  for (const auto &v : s.values) if (v.key == "state") state = v.value;
  const auto identity = state+":"+s.message;
  if (identity == previous_ && Health::steady()-published_ < 1.) return;
  if (identity != previous_) {
    if (s.level == s.ERROR) RCLCPP_ERROR(logger_, "%s %s: %s", s.name.c_str(), state.c_str(), s.message.c_str());
    else if (s.level == s.WARN) RCLCPP_WARN(logger_, "%s %s: %s", s.name.c_str(), state.c_str(), s.message.c_str());
    else RCLCPP_INFO(logger_, "%s %s: %s", s.name.c_str(), state.c_str(), s.message.c_str());
  }
  diagnostic_msgs::msg::DiagnosticArray message;
  message.header.stamp = now;  // Report time only; evidence ages/stamps are separate fields.
  message.status.push_back(s);
  pub_->publish(message);
  previous_ = identity; published_ = Health::steady();
}
}  // namespace rover_perception
