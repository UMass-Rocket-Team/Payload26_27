#include "entry.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"

namespace lane_goal_entry
{
using Pursuit = nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController;

class Controller final : public Pursuit
{
public:
  void setPlan(const nav_msgs::msg::Path & path) override
  {
    if (path.poses.empty() || path.header.frame_id != "odom") {
      throw nav2_core::InvalidPath("Expected a lane in odom");
    }
    checkedYaw(path.poses.back());
    Pursuit::setPlan(path);
    goal_ = path.poses.back();  // Keep the endpoint independent of path pruning.
  }

  TwistStamped computeVelocityCommands(
    const PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * checker) override
  {
    // Preserve collision checks, failures and header. Only Nav2 decides success.
    auto cmd = Pursuit::computeVelocityCommands(pose, velocity, checker);
    requestStop(pose, goal_, cmd);
    return cmd;
  }

private:
  PoseStamped goal_;
};
}  // namespace lane_goal_entry

PLUGINLIB_EXPORT_CLASS(lane_goal_entry::Controller, nav2_core::Controller)
