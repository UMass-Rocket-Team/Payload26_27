#pragma once

#include <cmath>
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace lane_goal_entry
{
using geometry_msgs::msg::PoseStamped;
using geometry_msgs::msg::TwistStamped;

inline double checkedYaw(const PoseStamped & p)
{
  const auto & q = p.pose.orientation;
  const double norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  if (p.header.frame_id != "odom" || !std::isfinite(p.pose.position.x) ||
    !std::isfinite(p.pose.position.y) || !std::isfinite(norm2) || std::abs(norm2 - 1.) > 1e-5)
  {
    throw nav2_core::ControllerException("Expected a valid odom pose for lane entry");
  }
  return tf2::getYaw(q);
}

// Re-evaluate on every cycle, just like the non-stateful stopped checker.
// The fixture pins these two limits against the active goal checker.
inline void requestStop(const PoseStamped & pose, const PoseStamped & goal, TwistStamped & cmd)
{
  const double yaw = checkedYaw(pose) - checkedYaw(goal);
  const double dx = pose.pose.position.x - goal.pose.position.x;
  const double dy = pose.pose.position.y - goal.pose.position.y;
  if (std::hypot(dx, dy) <= 0.05 && std::abs(std::remainder(yaw, 2*M_PI)) <= M_PI/36) {
    cmd.twist = geometry_msgs::msg::Twist{};
  }
}
}  // namespace lane_goal_entry
