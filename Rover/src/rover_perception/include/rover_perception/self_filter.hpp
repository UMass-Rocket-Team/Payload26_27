#pragma once
#include <Eigen/Geometry>
#include <string>
#include <vector>

namespace rover_perception {
enum class Shape { Box, Cylinder, Sphere };
struct Volume {
  std::string frame;
  Shape shape;
  // Box: XYZ lengths; cylinder: radius, length, 0; sphere: radius, 0, 0.
  Eigen::Vector3d dimensions;
  Eigen::Isometry3d link_from_volume = Eigen::Isometry3d::Identity();
};
struct ResolvedVolume {
  Volume volume;
  Eigen::Isometry3d volume_from_body = Eigen::Isometry3d::Identity();
};
void validate_volume(const Volume &volume);
bool inside_rover(const Eigen::Vector3d &body_point,
                  const std::vector<ResolvedVolume> &volumes, double padding);
}  // namespace rover_perception
