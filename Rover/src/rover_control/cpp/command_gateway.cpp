#include <chrono>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <set>
#include <string>
#include <vector>

#include "motion.hpp"

namespace rover_control {
// ROS wrapper around MotionLimiter: receive requests, then publish limited
// commands at a fixed rate through the existing drivetrain's interface.
class CommandGateway : public rclcpp::Node {
 public:
  CommandGateway() : Node("command_gateway") {
    Limits limits;
    auto bounds = [this](const std::string& name, Bounds fallback) {
      return Bounds{parameter(name + ".min", fallback.min), parameter(name + ".max", fallback.max)};
    };
    limits.linear_velocity = bounds("linear_velocity", limits.linear_velocity);
    limits.angular_velocity = bounds("angular_velocity", limits.angular_velocity);
    limits.linear_acceleration = bounds("linear_acceleration", limits.linear_acceleration);
    limits.angular_acceleration = bounds("angular_acceleration", limits.angular_acceleration);
    limits.publish_rate = parameter("publish_rate_hz", limits.publish_rate);
    limits.source_timeout = parameter("source_timeout_sec", limits.source_timeout);
    limits.controller_timeout = parameter("controller_timeout_sec", limits.controller_timeout);
    limits.validate();
    limits_ = limits;
    timeout_ = limits.source_timeout;
    body_frame_ = parameter<std::string>("body_frame", "base_link");
    const auto topic = parameter<std::string>("downstream_topic", "/diff_drive_controller/cmd_vel");
    const auto type = parameter<std::string>("downstream_type", "geometry_msgs/msg/TwistStamped");
    if (body_frame_.empty() || topic.empty() || topic == "/rover/cmd_vel" ||
        type != "geometry_msgs/msg/TwistStamped")
      throw std::invalid_argument(
          "nonempty frame, distinct output topic, and TwistStamped adapter required");
    limiter_ = std::make_unique<MotionLimiter>(limits);
    // Keep only the newest pending message to avoid a backlog of old commands.
    publisher_ = create_publisher<geometry_msgs::msg::TwistStamped>(topic, rclcpp::QoS(1));
    subscription_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "/rover/cmd_vel", rclcpp::QoS(1),
        // This callback runs for each request. It updates the target; the timer
        // below independently decides what command to send to the drivetrain.
        [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
          const auto& t = msg->twist;
          const auto ros_now = get_clock()->now();
          const auto& stamp = msg->header.stamp;
          // Also reject queued old requests and mismatched frames. Receipt time,
          // not this header, is the sole source watchdog clock.
          const double age =
              ros_now.seconds() - (static_cast<double>(stamp.sec) + stamp.nanosec * 1e-9);
          const bool header_ok = msg->header.frame_id == body_frame_ && stamp.sec >= 0 &&
                                 stamp.nanosec < 1000000000u &&
                                 (stamp.sec != 0 || stamp.nanosec != 0) &&
                                 ros_now.nanoseconds() > 0 && age >= -timeout_ && age <= timeout_;
          const double received_at = steady_seconds();
          const bool accepted = limiter_->receive(
              {t.linear.x, t.angular.z}, {t.linear.y, t.linear.z, t.angular.x, t.angular.y},
              received_at, header_ok);
          // Diagnostics observe the limiter's decision; they never change it.
          if (!accepted) {
            const char* reason = "timestamp is invalid, stale, or too far in the future";
            if (!std::isfinite(t.linear.x))
              reason = "linear velocity is not finite";
            else if (!std::isfinite(t.angular.z))
              reason = "angular velocity is not finite";
            else if (!valid_motion({t.linear.x, t.angular.z},
                                   {t.linear.y, t.linear.z, t.angular.x, t.angular.y}))
              reason = "unsupported axes must be finite and zero";
            else if (msg->header.frame_id != body_frame_)
              reason = "body frame mismatch";
            // Each reason appears once per invalid episode, even if bad reasons alternate.
            if (invalid_reasons_.insert(reason).second)
              RCLCPP_ERROR(get_logger(), "Rejected command: %s", reason);
            stop_reason_ = "invalid command";
            return;
          }
          invalid_reasons_.clear();
          last_valid_receipt_ = received_at;
          timed_out_ = false;
          requested_stop_ = t.linear.x == 0.0 && t.angular.z == 0.0;
          stop_reason_ = "zero command";
          report_limit(t.linear.x, limits_.linear_velocity, "linear", "m/s", linear_warning_,
                       received_at);
          report_limit(t.angular.z, limits_.angular_velocity, "angular", "rad/s", angular_warning_,
                       received_at);
        });
    if (std::string(publisher_->get_topic_name()) == subscription_->get_topic_name())
      throw std::invalid_argument("request and output topics must remain distinct after remapping");
    // This timer keeps running if source messages stop, allowing a timeout ramp.
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / limits.publish_rate),
                               [this]() { tick(); });
    RCLCPP_INFO(get_logger(), "C&C started, publishing at %.3g Hz to %s", limits.publish_rate,
                topic.c_str());
  }

 private:
  struct LimitWarning {
    std::optional<double> request;
    double logged_at{0.0};
  };
  void report_limit(double request, Bounds bounds, const char* axis, const char* units,
                    LimitWarning& warning, double now) {
    const double clamped = bounds.clamp(request);
    if (request == clamped) {
      warning.request.reset();
      return;
    }
    // Repeat only after clearing, or for a changed request (0.01 SI units),
    // at most once a second during a continuously changing violation.
    if (!warning.request ||
        (std::abs(request - *warning.request) >= 0.01 && now - warning.logged_at >= 1.0)) {
      RCLCPP_WARN(get_logger(), "Requested %s %.3f %s, clamped to %.3f %s", axis, request, units,
                  clamped, units);
      warning.request = request;
      warning.logged_at = now;
    }
  }
  template <class T>
  T parameter(const std::string& name, T fallback) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, fallback, descriptor);
  }
  static double steady_seconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }
  void tick() {
    const double steady_now = steady_seconds();
    const auto ros_now = get_clock()->now();
    // A simulation reset can rewind ROS time. Discard any request from the old
    // timeline; the limiter still measures elapsed time with the steady clock.
    if (last_ros_time_ && ros_now.nanoseconds() < *last_ros_time_) {
      limiter_->invalidate();
      stop_reason_ = "ROS time reset";
    }
    last_ros_time_ = ros_now.nanoseconds();
    const bool fresh = limiter_->fresh(steady_now);
    // Invalid requests clear the limiter immediately, but must not erase the
    // last valid receipt used to report a subsequent source timeout accurately.
    if (last_valid_receipt_ && !timed_out_ && steady_now - *last_valid_receipt_ >= timeout_) {
      RCLCPP_WARN(get_logger(), "No valid commands received for %.0f ms", timeout_ * 1000.0);
      timed_out_ = true;
      stop_reason_ = "source timeout";
    }
    const bool stopping = (!fresh || requested_stop_) &&
                          (previous_output_.linear != 0.0 || previous_output_.angular != 0.0);
    if (stopping && !was_stopping_)
      RCLCPP_INFO(get_logger(), "Decelerating to zero (%s)", stop_reason_);
    was_stopping_ = stopping;
    // Publish every cycle, including while slowing down after source loss.
    const auto output = limiter_->tick(steady_now);
    previous_output_ = output;
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = ros_now;
    msg.header.frame_id = body_frame_;
    msg.twist.linear.x = output.linear;
    msg.twist.angular.z = output.angular;
    publisher_->publish(msg);
  }
  double timeout_{};
  std::string body_frame_;
  Limits limits_;
  MotionCommand previous_output_;
  bool requested_stop_{true}, timed_out_{false}, was_stopping_{false};
  const char* stop_reason_{"no valid command"};
  std::optional<double> last_valid_receipt_;
  std::set<std::string> invalid_reasons_;
  LimitWarning linear_warning_, angular_warning_;
  std::optional<int64_t> last_ros_time_;
  std::unique_ptr<MotionLimiter> limiter_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr publisher_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace rover_control

int main(int argc, char** argv) {
  // Disable the external (file) sink before ROS initializes its logging backend.
  // Keep console severity configurable with the usual --ros-args --log-level.
  std::vector<const char*> arguments(argv, argv + argc);
  arguments.insert(arguments.end(),
                   {"--ros-args", "--disable-external-lib-logs", "--disable-rosout-logs"});
  rclcpp::init(static_cast<int>(arguments.size()), arguments.data());
  try {
    rclcpp::spin(std::make_shared<rover_control::CommandGateway>());
  } catch (const std::exception& error) {
    RCLCPP_ERROR(rclcpp::get_logger("command_gateway"), "Configuration failure: %s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
