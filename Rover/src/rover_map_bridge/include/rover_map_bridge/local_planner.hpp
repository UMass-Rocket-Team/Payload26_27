#pragma once

#include <functional>
#include <memory>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/clock.hpp>
#include "rover_map_bridge/msg/snapshot.hpp"

namespace rover_map_bridge {
// One bound, straight odom segment. The route owner retains the nominal path
// and supplies the frozen progress and the most recent stopped feedback.
struct Request {
  std::string segment_id;
  nav_msgs::msg::Path nominal;
  double progress_m = 0.;
  geometry_msgs::msg::PoseStamped pose;
  geometry_msgs::msg::TwistStamped velocity;
  bool dwell_confirmed = false;
  // Optional additional planning reserve for a tracker that can stop
  // within a tolerance of a corner. Never reduce the footprint margin.
  double tracking_margin_m = 0.;
};

enum class Decision { clear, stop, detour, blocked, invalid, expired };
struct Detour {
  Decision decision = Decision::invalid;
  std::string segment_id;
  uint64_t epoch = 0, generation = 0;
  double start_m = 0., rejoin_m = 0.;
  int side = 0;  // +1 left, -1 right in the active segment's direction
  double length_m = 0., lateral_m = 0., clearance_m = 0.;
  double graded_cost_m = 0.;
  // Each leg is a separate forward FollowPath request. Stop and align at
  // each junction, then align to the nominal heading at the rejoin pose.
  std::vector<nav_msgs::msg::Path> legs;
  geometry_msgs::msg::PoseStamped rejoin;
  geometry_msgs::msg::PoseStamped resume_check;
};

class LocalPlanner {
 public:
  using Current = std::function<bool(const msg::Snapshot &)>;
  explicit LocalPlanner(rclcpp::Clock::SharedPtr clock);
  ~LocalPlanner();
  // The caller must check the authoritative generation, receipt age,
  // pipeline health and TF in current(). Cancellation is checked during A*.
  Detour plan(msg::Snapshot::ConstSharedPtr map, const Request &request, const Current &current);
  // Check remaining legs against a fresh map without switching sides.
  bool revalidate(const msg::Snapshot &map, const Detour &detour, size_t next_leg,
                  const geometry_msgs::msg::PoseStamped &pose, const Current &current) const;
  bool rejoined(const msg::Snapshot &map, const Detour &detour, const Request &feedback,
                const Current &current) const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace rover_map_bridge
