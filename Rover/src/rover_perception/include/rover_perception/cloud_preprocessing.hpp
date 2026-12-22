#pragma once
#include "rover_perception/scan.hpp"
#include "rover_perception/self_filter.hpp"
#include <array>

namespace rover_perception {
struct Layout {
  std::array<std::size_t, 3> xyz{};
  std::size_t count = 0;
};
// Empty string means the FLOAT32 XYZ schema and complete payload are valid.
std::string validate_cloud(const sensor_msgs::msg::PointCloud2 &cloud, Layout &layout);
Scan preprocess(const sensor_msgs::msg::PointCloud2 &cloud,
                const Eigen::Isometry3d &body_from_sensor,
                const std::vector<ResolvedVolume> &volumes,
                double minimum_range, double maximum_range, double padding);
sensor_msgs::msg::PointCloud2 filtered_cloud(const sensor_msgs::msg::PointCloud2 &raw,
                                           const Scan &scan);
}  // namespace rover_perception
