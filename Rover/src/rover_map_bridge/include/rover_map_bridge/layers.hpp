#pragma once

#include <chrono>
#include <mutex>
#include <nav2_costmap_2d/obstacle_layer.hpp>
#include <rover_map_bridge/msg/snapshot.hpp>

namespace rover_map_bridge {
bool freshPose(const geometry_msgs::msg::PoseStamped &, int64_t now);
bool validSnapshot(const msg::Snapshot &, int64_t now);

class AuditedObstacleLayer : public nav2_costmap_2d::ObstacleLayer {
 public:
  int64_t latestMarkingStamp() const;
};

class SnapshotLayer : public nav2_costmap_2d::Layer {
 public:
  void activate() override;
  void deactivate() override;
  void reset() override;
  msg::Snapshot::ConstSharedPtr applied();
  bool isClearable() override { return false; }
  void updateBounds(double, double, double, double *, double *, double *, double *) override;
  void updateCosts(nav2_costmap_2d::Costmap2D &, int, int, int, int) override;

 protected:
  void onInitialize() override;

 private:
  using Snapshot = msg::Snapshot;
  using Steady = std::chrono::steady_clock;
  void receive(Snapshot::ConstSharedPtr);
  bool usable(const nav2_costmap_2d::Costmap2D &) const;
  std::mutex mutex_;
  rclcpp::Subscription<Snapshot>::SharedPtr subscription_;
  rclcpp::Publisher<Snapshot>::SharedPtr mirror_pub_;
  Snapshot::ConstSharedPtr pending_;
  Snapshot::ConstSharedPtr applied_;
  Steady::time_point received_, clock_progress_;
  int64_t last_ros_ = 0;
  uint64_t epoch_ = 0, generation_ = 0;
  bool active_ = false, rewound_ = false;
};
}  // namespace rover_map_bridge
