#include <chrono>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>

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
          const bool accepted = limiter_->receive(
              {t.linear.x, t.angular.z}, {t.linear.y, t.linear.z, t.angular.x, t.angular.y},
              steady_seconds(), header_ok);
          if (!accepted && !invalid_)
            RCLCPP_WARN(get_logger(),
                        "Invalid request: targeting zero (axes, values, frame or stamp)");
          invalid_ = !accepted;
        });
    if (std::string(publisher_->get_topic_name()) == subscription_->get_topic_name())
      throw std::invalid_argument("request and output topics must remain distinct after remapping");
    // This timer keeps running if source messages stop, allowing a timeout ramp.
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / limits.publish_rate),
                               [this]() { tick(); });
    RCLCPP_INFO(get_logger(),
                "Output %s; desired controller timeout %.3fs must be configured independently",
                topic.c_str(), limits.controller_timeout);
  }

 private:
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
    if (last_ros_time_ && ros_now.nanoseconds() < *last_ros_time_) limiter_->invalidate();
    last_ros_time_ = ros_now.nanoseconds();
    const bool fresh = limiter_->fresh(steady_now);
    if (fresh != was_fresh_) {
      RCLCPP_INFO(get_logger(), "%s",
                  fresh ? "Source fresh" : "Source timeout/invalid: ramping to zero");
      was_fresh_ = fresh;
    }
    // Publish every cycle, including while slowing down after source loss.
    const auto output = limiter_->tick(steady_now);
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = ros_now;
    msg.header.frame_id = body_frame_;
    msg.twist.linear.x = output.linear;
    msg.twist.angular.z = output.angular;
    publisher_->publish(msg);
  }
  double timeout_{};
  std::string body_frame_;
  bool invalid_{false}, was_fresh_{false};
  std::optional<int64_t> last_ros_time_;
  std::unique_ptr<MotionLimiter> limiter_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr publisher_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace rover_control

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<rover_control::CommandGateway>());
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("command_gateway"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
