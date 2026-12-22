#pragma once
#include <Eigen/Core>
#include <std_msgs/msg/header.hpp>
#include <string>

namespace rover_perception {
// Plane coefficients use header.frame_id; acquisition_header preserves the raw
// measurement context. Validity means a nominal reference exists, not that the
// rover is level or that terrain has been observed.
struct GroundReference {
  std_msgs::msg::Header header, acquisition_header;
  Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
  double offset = 0;
  bool valid = false;
  std::string reason = "no_reference";
  double signed_height(const Eigen::Vector3d &point) const;
};
GroundReference fixed_ground_reference(double support_height, const std::string &frame,
                                      const std_msgs::msg::Header &acquisition);
}  // namespace rover_perception
