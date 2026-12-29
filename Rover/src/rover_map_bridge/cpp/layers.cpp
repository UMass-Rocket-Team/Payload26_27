#include "rover_map_bridge/layers.hpp"

#include <algorithm>
#include <cmath>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace rover_map_bridge {
namespace {
constexpr auto max_age = std::chrono::milliseconds(300);
constexpr int64_t max_age_ns = 300000000;
constexpr int64_t future_ns = 50000000;

int64_t stamp(const builtin_interfaces::msg::Time &t) {
  if (t.sec < 0 || t.nanosec >= 1000000000) return 0;
  return int64_t(t.sec) * 1000000000 + t.nanosec;
}

bool fresh(int64_t now, int64_t sample) {
  return sample > 0 && now - sample <= max_age_ns && sample - now <= future_ns;
}
}  // namespace

bool freshPose(const geometry_msgs::msg::PoseStamped &pose, int64_t now) {
  const auto &p = pose.pose.position;
  const auto &q = pose.pose.orientation;
  const auto norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  return pose.header.frame_id == "odom" && fresh(now, stamp(pose.header.stamp)) &&
         std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
         std::isfinite(norm) && std::abs(norm - 1.) <= 1e-6;
}

bool validSnapshot(const msg::Snapshot &s, int64_t now) {
  if (!s.valid || !s.epoch || !s.generation || s.base_frame != "base_link" ||
      !freshPose(s.pose, now) || !std::isfinite(s.origin_x) || !std::isfinite(s.origin_y) ||
      !std::isfinite(s.resolution) || s.resolution <= 0. || !s.width || !s.height ||
      s.cells.size() != size_t(s.width) * s.height || s.padded_footprint.size() < 3) return false;
  for (const auto &point : s.padded_footprint)
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || point.z != 0.) return false;
  return fresh(now, stamp(s.update_stamp)) && stamp(s.update_stamp) <= now &&
         stamp(s.observation_stamp) <= stamp(s.update_stamp) + future_ns &&
         stamp(s.pose.header.stamp) <= stamp(s.update_stamp) + future_ns &&
         fresh(now, stamp(s.observation_stamp));
}

int64_t AuditedObstacleLayer::latestMarkingStamp() const {
  std::vector<nav2_costmap_2d::Observation> observations;
  if (!getMarkingObservations(observations)) return 0;
  int64_t latest = 0;
  for (const auto &observation : observations)
    latest = std::max(latest, stamp(observation.cloud_->header.stamp));
  return latest;
}

void SnapshotLayer::onInitialize() {
  auto node = node_.lock();
  if (!node || layered_costmap_->isRolling() || layered_costmap_->getPlugins()->size() != 1 ||
      !layered_costmap_->getFilters()->empty() ||
      layered_costmap_->getGlobalFrameID() != "odom" ||
      node->get_parameter("robot_base_frame").as_string() != "base_link")
    throw std::invalid_argument("SnapshotLayer requires a sole, fixed odom grid with base_link");
  enabled_ = true;
  current_ = false;
  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  mirror_pub_ = rclcpp::create_publisher<Snapshot>(*node, "/navigation/e0/applied", rclcpp::QoS(1));
  subscription_ = node->create_subscription<Snapshot>("/perception/map_snapshot", rclcpp::QoS(1),
    [this](Snapshot::ConstSharedPtr message) { receive(std::move(message)); }, options);
}

void SnapshotLayer::activate() {
  std::lock_guard lock(mutex_);
  pending_.reset();
  applied_.reset();
  current_ = false;
  active_ = true;
}

void SnapshotLayer::deactivate() {
  std::lock_guard lock(mutex_);
  active_ = false;
  if (applied_) mirror_pub_->publish(Snapshot{});
  current_ = false;
  pending_.reset();
  applied_.reset();
}

void SnapshotLayer::reset() {
  std::lock_guard lock(mutex_);
  current_ = false;
  if (applied_) mirror_pub_->publish(Snapshot{});
  pending_.reset();
  applied_.reset();
}

msg::Snapshot::ConstSharedPtr SnapshotLayer::applied() {
  auto *grid = layered_costmap_->getCostmap();
  std::lock_guard grid_lock(*grid->getMutex());
  std::lock_guard lock(mutex_);
  if (!applied_ || applied_ != pending_ || !usable(*grid) ||
      !validSnapshot(*applied_, clock_->now().nanoseconds())) return {};
  return applied_;
}

void SnapshotLayer::receive(Snapshot::ConstSharedPtr message) {
  std::lock_guard lock(mutex_);
  if (!active_) return;
  if (applied_) mirror_pub_->publish(Snapshot{});
  applied_.reset();
  pending_.reset();
  if (!message->epoch || !message->generation || message->epoch < epoch_ ||
      (message->epoch == epoch_ && message->generation <= generation_)) return;
  epoch_ = message->epoch;
  generation_ = message->generation;
  if (!message->valid) return;
  received_ = Steady::now();
  pending_ = std::move(message);
}

bool SnapshotLayer::usable(const nav2_costmap_2d::Costmap2D &grid) const {
  if (!pending_ || rewound_ || last_ros_ <= 0 || Steady::now() - received_ > max_age ||
      Steady::now() - clock_progress_ > max_age) return false;
  const auto &s = *pending_;
  return validSnapshot(s, last_ros_) && s.width == grid.getSizeInCellsX() &&
         s.height == grid.getSizeInCellsY() && s.resolution == grid.getResolution() &&
         s.padded_footprint == getFootprint();
}

void SnapshotLayer::updateBounds(double, double, double, double *min_x, double *min_y,
                                 double *max_x, double *max_y) {
  // Always replace the entire grid, including on revocation. Never shift a
  // rolling origin relative to the controller's independently sampled pose.
  auto *grid = layered_costmap_->getCostmap();
  *min_x = grid->getOriginX();
  *min_y = grid->getOriginY();
  *max_x = *min_x + grid->getSizeInCellsX() * grid->getResolution();
  *max_y = *min_y + grid->getSizeInCellsY() * grid->getResolution();
}

void SnapshotLayer::updateCosts(nav2_costmap_2d::Costmap2D &grid, int min_i, int min_j,
                                int max_i, int max_j) {
  std::lock_guard lock(mutex_);
  const auto now = clock_->now().nanoseconds();
  if (now < last_ros_) rewound_ = true;
  if (now > last_ros_) clock_progress_ = Steady::now();
  last_ros_ = now;
  const auto count = size_t(grid.getSizeInCellsX()) * grid.getSizeInCellsY();
  current_ = active_ && min_i == 0 && min_j == 0 && max_i == int(grid.getSizeInCellsX()) &&
             max_j == int(grid.getSizeInCellsY()) && usable(grid);
  if (!current_) {
    if (applied_) mirror_pub_->publish(Snapshot{});
    pending_.reset();
    applied_.reset();
    std::fill_n(grid.getCharMap(), count, nav2_costmap_2d::LETHAL_OBSTACLE);
    return;
  }
  const auto &s = *pending_;
  if (grid.getOriginX() != s.origin_x || grid.getOriginY() != s.origin_y)
    grid.resizeMap(s.width, s.height, s.resolution, s.origin_x, s.origin_y);
  std::copy(s.cells.begin(), s.cells.end(), grid.getCharMap());
  if (applied_ != pending_) mirror_pub_->publish(s);
  applied_ = pending_;
}
}  // namespace rover_map_bridge

PLUGINLIB_EXPORT_CLASS(rover_map_bridge::AuditedObstacleLayer, nav2_costmap_2d::Layer)
PLUGINLIB_EXPORT_CLASS(rover_map_bridge::SnapshotLayer, nav2_costmap_2d::Layer)
