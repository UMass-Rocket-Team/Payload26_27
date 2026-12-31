#include "rover_map_bridge/layers.hpp"
#include "rover_map_bridge/goal_source.hpp"
#include "rover_map_bridge/msg/checked_command.hpp"

#include <algorithm>
#include <cmath>
#include <nav2_behaviors/plugins/spin.hpp>
#include <nav2_core/controller_exceptions.hpp>
#include <nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp>
#include <nav2_util/robot_utils.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.hpp>

namespace rover_map_bridge {
using msg::CheckedCommand;
using msg::Snapshot;
using geometry_msgs::msg::PoseStamped;
using geometry_msgs::msg::TwistStamped;
using Steady = std::chrono::steady_clock;
using namespace std::chrono_literals;

namespace {
// A full pivot fits inside the disk through the farthest padded corner.
// Test the nearest point of each cell square, including interior obstacles.
bool clearPivot(const Snapshot &map, const PoseStamped &pose) {
  double radius = 0.;
  for (const auto &point : map.padded_footprint)
    radius = std::max(radius, std::hypot(point.x, point.y));
  const auto x = (pose.pose.position.x - map.origin_x) / map.resolution;
  const auto y = (pose.pose.position.y - map.origin_y) / map.resolution;
  const auto r = radius / map.resolution;
  if (r <= 0. || x-r <= 0. || y-r <= 0. || x+r >= map.width || y+r >= map.height)
    return false;
  for (int row = std::floor(y-r); row <= std::floor(y+r); ++row) {
    for (int col = std::floor(x-r); col <= std::floor(x+r); ++col) {
      const auto dx = std::max(0., std::abs(col + .5 - x) - .5);
      const auto dy = std::max(0., std::abs(row + .5 - y) - .5);
      if (dx*dx + dy*dy <= r*r && map.cells[size_t(row)*map.width + col] >= 253) return false;
    }
  }
  return true;
}

CheckedCommand checkedCommand(const Snapshot &map, const PoseStamped &pose, const TwistStamped &cmd) {
  CheckedCommand result;
  result.epoch = map.epoch;
  result.generation = map.generation;
  result.pose = pose;
  result.command = cmd;
  return result;
}
}  // namespace

// Jazzy Spin's collision method is nonvirtual. Retain the stock action,
// initialization, feedback and limits, but calculate a bound candidate once.
class SnapshotSpin final : public nav2_behaviors::Spin {
  using Status = nav2_behaviors::Status;
  using Result = nav2_behaviors::ResultStatus;
  using Key = std::pair<uint64_t, uint64_t>;

 public:
  void onConfigure() override {
    Spin::onConfigure();
    auto node = node_.lock();
    if (local_frame_ != "odom" || robot_base_frame_ != "base_link" ||
        !node->get_parameter("enable_stamped_cmd_vel").as_bool() ||
        !(min_rotational_vel_ > 0. && min_rotational_vel_ <= max_rotational_vel_ &&
          max_rotational_vel_ <= .75 && rotational_acc_lim_ > 0. && rotational_acc_lim_ <= .75))
      throw std::invalid_argument("Invalid snapshot Spin profile");
    output_ = rclcpp::create_publisher<CheckedCommand>(*node, "/navigation/e0/spin", 1);
    input_ = node->create_subscription<Snapshot>("/perception/map_snapshot", 1,
      [this](Snapshot::ConstSharedPtr map) {
        std::lock_guard lock(mutex_);
        const Key key{map->epoch, map->generation};
        snapshot_.reset();
        if (key <= latest_) return;
        latest_ = key;
        received_ = Steady::now();
        if (map->valid) snapshot_ = std::move(map);
      });
    rcl_jump_threshold_t threshold{};
    threshold.min_backward.nanoseconds = -1;
    jump_ = clock_->create_jump_callback(nullptr, [this](const rcl_time_jump_t &) {
      std::lock_guard lock(mutex_);
      rewound_ = true;
      snapshot_.reset();
    }, threshold);
  }

  void onCleanup() override {
    jump_.reset();
    input_.reset();
    output_.reset();
    std::lock_guard lock(mutex_);
    snapshot_.reset();
  }

  Result onRun(const std::shared_ptr<const SpinActionGoal> goal) override {
    if (!std::isfinite(goal->target_yaw)) return {Status::FAILED, SpinActionResult::UNKNOWN};
    started_ = Steady::now();
    last_stamp_ = 0;
    return Spin::onRun(goal);
  }

  Result onCycleUpdate() override {
    if (command_time_allowance_.seconds() > 0. && clock_->now() > end_time_)
      return stop(Status::FAILED, SpinActionResult::TIMEOUT);
    PoseStamped pose;
    if (!nav2_util::getCurrentPose(pose, *tf_, local_frame_, robot_base_frame_, transform_tolerance_) ||
        !freshPose(pose, clock_->now().nanoseconds()))
      return stop(Status::FAILED, SpinActionResult::TF_ERROR);
    const auto yaw = tf2::getYaw(pose.pose.orientation);
    relative_yaw_ += std::remainder(yaw - prev_yaw_, 2. * M_PI);
    prev_yaw_ = yaw;
    feedback_->angular_distance_traveled = static_cast<float>(relative_yaw_);
    action_server_->publish_feedback(feedback_);
    const auto remaining = std::abs(cmd_yaw_) - std::abs(relative_yaw_);
    if (remaining < 1e-6) return stop(Status::SUCCEEDED, SpinActionResult::NONE);

    Snapshot::ConstSharedPtr map;
    bool awaiting_first;
    {
      std::lock_guard lock(mutex_);
      map = snapshot_;
      awaiting_first = !rewound_ && latest_ == Key{};
    }
    const auto now = clock_->now().nanoseconds();
    // DDS can deliver a new map just ahead of the local /clock tick. A
    // future update can only request zero, never a candidate. Keep the
    // acquisition and pose checks on the actual clock for every command.
    if (awaiting_first && Steady::now()-started_ < 100ms) return hold();
    if (map && !validSnapshot(*map, now) && validSnapshot(*map, now+50000000)) {
      const auto stamp = rclcpp::Time(map->update_stamp,clock_->get_clock_type()).nanoseconds();
      if (stamp > now && Steady::now()-receivedTime() < 50ms) return hold();
    }
    if (!map || !validSnapshot(*map, now) || !clearPivot(*map, pose))
      return stop(Status::FAILED, SpinActionResult::COLLISION_AHEAD);
    TwistStamped cmd;
    cmd.header.frame_id = robot_base_frame_;
    const auto stamp = clock_->now();
    cmd.header.stamp = stamp;
    const auto speed = std::sqrt(2. * rotational_acc_lim_ * remaining);
    cmd.twist.angular.z = std::copysign(std::clamp(speed, min_rotational_vel_, max_rotational_vel_), cmd_yaw_);
    std::unique_lock lock(mutex_);
    if (!rewound_ && snapshot_ && snapshot_ != map) {
      lock.unlock();
      return hold();
    }
    if (rewound_ || snapshot_ != map || Steady::now() - received_ > 300ms) {
      lock.unlock();
      return stop(Status::FAILED, SpinActionResult::COLLISION_AHEAD);
    }
    // A wall-timed behavior cycle may run again before /clock advances.
    // Keep the original time and request zero until a new stamp is available.
    if (stamp.nanoseconds() <= last_stamp_) {
      lock.unlock();
      if (stamp.nanoseconds() < last_stamp_) return stop(Status::FAILED, SpinActionResult::TF_ERROR);
      return hold();
    }
    auto candidate = checkedCommand(*map, pose, cmd);
    candidate.goal_id = action_server_->get_current_goal_id();
    output_->publish(candidate);
    last_stamp_ = stamp.nanoseconds();
    return {Status::RUNNING, SpinActionResult::NONE};
  }

  void onActionCompletion(std::shared_ptr<SpinActionResult>) override {
    output_->publish(CheckedCommand{});
  }

 private:
  Steady::time_point receivedTime() {
    std::lock_guard lock(mutex_);
    return received_;
  }
  Result hold() {
    output_->publish(CheckedCommand{});
    return stop(Status::RUNNING, SpinActionResult::NONE);
  }
  Result stop(Status state, uint16_t code) {
    stopRobot();
    return {state, code};
  }
  std::mutex mutex_;
  Key latest_{};
  Steady::time_point received_, started_;
  int64_t last_stamp_ = 0;
  bool rewound_ = false;
  Snapshot::ConstSharedPtr snapshot_;
  rclcpp::JumpHandler::SharedPtr jump_;
  rclcpp::Subscription<Snapshot>::SharedPtr input_;
  rclcpp::Publisher<CheckedCommand>::SharedPtr output_;
};

using Pursuit = nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController;
class SnapshotController final : public Pursuit {
 public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent, std::string name,
                 std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override {
    Pursuit::configure(parent, name, tf, map);
    const auto &plugins = *map->getLayeredCostmap()->getPlugins();
    if (plugins.size() == 1) layer_ = std::dynamic_pointer_cast<SnapshotLayer>(plugins.front());
    if (!layer_) throw nav2_core::ControllerException("Expected a sole snapshot layer");
    source_ = std::dynamic_pointer_cast<GoalSource>(parent.lock());
    output_ = rclcpp::create_publisher<CheckedCommand>(*parent.lock(), "/navigation/e0/track", 1);
  }

  TwistStamped computeVelocityCommands(const PoseStamped &pose, const geometry_msgs::msg::Twist &velocity,
                                       nav2_core::GoalChecker *checker) override {
    std::lock_guard lock(*costmap_->getMutex());
    const auto source = source_.lock();
    const auto goal = source ? source->currentGoal() : std::array<uint8_t, 16>{};
    const auto map = layer_->applied();
    if (!freshPose(pose, node_.lock()->now().nanoseconds())) {
      output_->publish(CheckedCommand{});
      throw nav2_core::NoValidControl("No current pose");
    }
    // FollowPath can run twice before TF supplies a new pose. Preserve the
    // acquisition stamp and withdraw motion until this goal has a newer pose.
    // A map update alone cannot make the same acquisition new again.
    const auto stamp = rclcpp::Time(pose.header.stamp).nanoseconds();
    if (source && goal == last_goal_ && stamp <= last_stamp_) {
      output_->publish(CheckedCommand{});
      if (stamp < last_stamp_) throw nav2_core::NoValidControl("Regressing pose stamp");
      return TwistStamped{};
    }
    // Delivery can occur between the server's isCurrent check and this
    // callback. Inhibit the entire cycle until the new grid is installed.
    if (!map) {
      output_->publish(CheckedCommand{});
      return TwistStamped{};
    }
    auto cmd = Pursuit::computeVelocityCommands(pose, velocity, checker);
    // Receipt can also invalidate the pinned generation during pursuit.
    // Discard the computed twist, just as for a pending grid on entry.
    // A subsequent command requires a new, current applied snapshot.
    if (layer_->applied() != map) {
      output_->publish(CheckedCommand{});
      return TwistStamped{};
    }
    // RPP copies the input pose header onto a body-relative twist. The
    // server assigns the base frame later. Bind the same body frame here
    // while preserving the original acquisition stamp and server return.
    if (cmd.header != pose.header) throw nav2_core::NoValidControl("Unexpected RPP header");
    auto candidate = checkedCommand(*map, pose, cmd);
    if (source && (goal == std::array<uint8_t, 16>{} || goal != source->currentGoal())) {
      output_->publish(CheckedCommand{});
      return TwistStamped{};
    }
    candidate.goal_id = goal;
    candidate.command.header.frame_id = map->base_frame;
    output_->publish(candidate);
    last_goal_ = goal;
    last_stamp_ = stamp;
    return cmd;
  }

 private:
  std::shared_ptr<SnapshotLayer> layer_;
  std::weak_ptr<GoalSource> source_;
  rclcpp::Publisher<CheckedCommand>::SharedPtr output_;
  std::array<uint8_t, 16> last_goal_{};
  int64_t last_stamp_ = 0;
};
}  // namespace rover_map_bridge

PLUGINLIB_EXPORT_CLASS(rover_map_bridge::SnapshotSpin, nav2_core::Behavior)
PLUGINLIB_EXPORT_CLASS(rover_map_bridge::SnapshotController, nav2_core::Controller)
