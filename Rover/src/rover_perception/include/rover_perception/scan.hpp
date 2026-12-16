#pragma once
#include <Eigen/Geometry>
#include "rover_perception/ground_reference.hpp"
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <cstddef>
#include <string>
#include <vector>

namespace rover_perception {
struct Point {
  Eigen::Vector3d sensor;
  Eigen::Vector3d body;
  std::size_t source_index;
};
struct Counts {
  std::size_t input = 0, nonfinite = 0, below_min = 0, above_max = 0;
  std::size_t self = 0, retained = 0;
};
struct Scan {
  std_msgs::msg::Header header;
  // Physical origin of the header's sensor frame, expressed in base_link.
  Eigen::Vector3d sensor_origin_body = Eigen::Vector3d::Zero();
  Counts counts;
  GroundReference ground;
  bool valid = false;
  std::string reason;
  std::vector<Point> points;
};
}  // namespace rover_perception
