#include "entry.hpp"
#include "gtest/gtest.h"
#include "nav2_core/controller.hpp"
#include "pluginlib/class_loader.hpp"

namespace lane_goal_entry
{
PoseStamped sample(double x, double yaw)
{
  PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.pose.position.x = x;
  pose.pose.orientation.z = std::sin(yaw/2);
  pose.pose.orientation.w = std::cos(yaw/2);
  return pose;
}

TEST(Entry, ApproachEntryAndDrift)
{
  TwistStamped moving;
  moving.header.frame_id = "base_link";
  moving.header.stamp.sec = 8;
  moving.twist.linear.x = .035;
  moving.twist.angular.z = -.01;
  const auto goal = sample(0., 0.);
  auto stopped = moving;
  stopped.twist = geometry_msgs::msg::Twist{};
  for (double x : {-.051, -.05, -.01, 0., .05, .051}) {
    auto cmd = moving;
    requestStop(sample(x, 0.), goal, cmd);
    EXPECT_EQ(cmd, std::abs(x) <= .05 ? stopped : moving);
  }
  auto cmd = moving;
  auto pose = sample(.04, 0.);
  pose.pose.position.y = .04;
  requestStop(pose, goal, cmd);
  EXPECT_EQ(cmd, moving);
  requestStop(sample(0., -.088), goal, cmd);
  EXPECT_EQ(cmd, moving);
  requestStop(sample(0., M_PI-.02), sample(0., -M_PI+.02), cmd);
  EXPECT_EQ(cmd, stopped);
}

TEST(Entry, MissingOrInvalidPose)
{
  TwistStamped cmd;
  auto pose = sample(0., 0.);
  EXPECT_THROW(requestStop(PoseStamped{}, pose, cmd), nav2_core::ControllerException);
  pose.pose.position.x = NAN;
  EXPECT_THROW(requestStop(pose, sample(0., 0.), cmd), nav2_core::ControllerException);
}

TEST(Entry, LoadsInstalledController)
{
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  auto controller = loader.createSharedInstance("lane_goal_entry::Controller");
  EXPECT_THROW(controller->setPlan(nav_msgs::msg::Path{}), nav2_core::InvalidPath);
}
}  // namespace lane_goal_entry
