#pragma once
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <functional>
#include <map>
#include <string>

namespace rover_perception {
// Receipt ages are steady-clock durations; acquisition ages stay in ROS time.
class Health {
 public:
  static double steady();
  Health(std::string name, double warning, double unavailable,
         std::function<double()> clock = steady);
  void require(const std::string &stage);
  void seen(const std::string &stage);
  void seen_age(const std::string &stage, double age);
  double age(const std::string &stage) const;
  void fault(const std::string &reason);
  void recovered();
  void clock(std::int64_t ros_ns);
  bool rewound() const { return rewound_; }
  void rewind() { rewound_ = true; }
  diagnostic_msgs::msg::DiagnosticStatus status() const;
  std::map<std::string, std::string> values;
 private:
  std::string name_, fault_;
  std::function<double()> time_;
  double warning_, unavailable_, started_, fault_since_ = 0;
  std::int64_t last_ros_ = 0;
  bool rewound_ = false;
  std::map<std::string, double> stages_;
};

// Regular publishers deliberately remain live before lifecycle activation.
class HealthOutput {
 public:
  template<class Node> explicit HealthOutput(Node &node) : logger_(node.get_logger()) {
    pub_ = rclcpp::create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      node, "/diagnostics", rclcpp::QoS(10));
  }
  void publish(const diagnostic_msgs::msg::DiagnosticStatus &status, const rclcpp::Time &now);
 private:
  rclcpp::Logger logger_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub_;
  std::string previous_;
  double published_ = 0;
};
}  // namespace rover_perception
