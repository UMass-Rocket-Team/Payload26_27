#pragma once
#include "rover_perception/scan.hpp"

namespace rover_perception {
enum class Category { Unknown, Ground, Traversable, Unconfirmed, Obstacle };
struct ClassifierConfig {
  double ground_tolerance_m = .005;
  double traversable_height_m = .015;
  double support_radius_m = .04;
  std::size_t minimum_support = 2;  // Includes the candidate itself, once.
};
struct Classification {
  bool valid = false;
  std::string reason = "no_classification";
  std_msgs::msg::Header header;
  Eigen::Vector3d sensor_origin_body = Eigen::Vector3d::Zero();
  std::vector<Category> labels;  // Same order as Scan.points.
  std::vector<std::size_t> support;
  std::size_t unknown = 0, ground = 0, traversable = 0;
  std::size_t candidates = 0, unique_candidates = 0, unconfirmed = 0, obstacles = 0;
};
void validate_classifier(const ClassifierConfig &config);
// Validate configuration once before repeated height comparisons.
Category height_category(double height, const ClassifierConfig &config);
Classification classify(const Scan &scan, const ClassifierConfig &config,
                        const std::string &body_frame);
sensor_msgs::msg::PointCloud2 classified_cloud(const sensor_msgs::msg::PointCloud2 &raw,
  const Scan &scan, const Classification &result, Category category);
}  // namespace rover_perception
