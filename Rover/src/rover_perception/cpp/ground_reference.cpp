#include "rover_perception/ground_reference.hpp"
#include <cmath>
#include <stdexcept>

namespace rover_perception {
double GroundReference::signed_height(const Eigen::Vector3d &point) const {
  if (!valid || header.frame_id.empty() || !normal.allFinite() ||
      std::abs(normal.norm()-1) > 1e-9 || normal.z() <= 0 ||
      !std::isfinite(offset) || !point.allFinite())
    throw std::invalid_argument("Signed height requires a valid upward normalized plane and finite point");
  return normal.dot(point)+offset;
}

GroundReference fixed_ground_reference(double support_height, const std::string &frame,
                                      const std_msgs::msg::Header &acquisition) {
  if (!std::isfinite(support_height) || support_height <= 0 || frame.empty())
    throw std::invalid_argument("Model-derived positive support height and body frame are required");
  GroundReference result;
  result.acquisition_header = acquisition;
  result.header = acquisition;
  result.header.frame_id = frame;
  result.offset = support_height;
  result.valid = acquisition.stamp.sec >= 0 && acquisition.stamp.nanosec < 1000000000 &&
                 (acquisition.stamp.sec > 0 || acquisition.stamp.nanosec > 0) &&
                 !acquisition.frame_id.empty();
  result.reason = result.valid ? "nominal_level_model" : "invalid_acquisition_context";
  return result;
}
}  // namespace rover_perception
