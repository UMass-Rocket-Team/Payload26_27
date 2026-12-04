#include "rover_localization/odometry.hpp"
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <atomic>
#include <memory>
#include <string>
#include <vector>

namespace rl = rover_localization;

class BodyOdometry : public rclcpp::Node {
 public:
  BodyOdometry() : Node("rover_body_odometry") {
    parent_ = declare_parameter<std::string>("odom_frame", "odom");
    child_ = declare_parameter<std::string>("base_frame", "base_link");
    native_parent_ = declare_parameter<std::string>("native_parent_frame", "camera_init");
    native_child_ = declare_parameter<std::string>("native_child_frame", "aft_mapped");
    max_age_ = declare_parameter<double>("max_age", 0.5);
    future_tolerance_ = declare_parameter<double>("future_tolerance", 0.05);
    const auto t = declare_parameter<std::vector<double>>("imu_to_base_translation", std::vector<double>{});
    const auto r = declare_parameter<std::vector<double>>("imu_to_base_rotation", std::vector<double>{});
    if (t.size()!=3 || r.size()!=9 || !std::isfinite(max_age_) || max_age_<=0 ||
        !std::isfinite(future_tolerance_) || future_tolerance_<0 || parent_.empty() ||
        child_.empty() || native_parent_.empty() || native_child_.empty() ||
        parent_==child_ || native_parent_==child_ || native_child_==parent_ ||
        native_child_==child_ || native_child_==native_parent_)
      throw std::invalid_argument("invalid frames, freshness or missing model-derived mounting transform");
    imu_T_base_.setIdentity();
    for (int i=0;i<3;++i) {
      imu_T_base_.translation()(i)=t[i];
      for (int j=0;j<3;++j) imu_T_base_.linear()(i,j)=r[3*i+j];
    }
    if (!imu_T_base_.matrix().allFinite() ||
        !(imu_T_base_.rotation().transpose()*imu_T_base_.rotation()).isApprox(Eigen::Matrix3d::Identity(),1e-8) ||
        std::abs(imu_T_base_.rotation().determinant()-1)>1e-8)
      throw std::invalid_argument("mounting rotation must be a finite proper rotation");
    rcl_jump_threshold_t threshold{};
    threshold.min_backward.nanoseconds=-1;
    clock_jump_ = get_clock()->create_jump_callback(nullptr,
        [this](const rcl_time_jump_t &jump) {
          if (jump.delta.nanoseconds<0) clock_rewound_.store(true);
        }, threshold);
    publisher_ = create_publisher<nav_msgs::msg::Odometry>("/odom", rclcpp::QoS(50));
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
    // Canonical odom adopts the native local gravity-aligned basis. This fixed
    // relation makes world debug clouds truthful without changing orientation.
    if (parent_ != native_parent_) {
      geometry_msgs::msg::TransformStamped fixed;
      fixed.header.frame_id=parent_; fixed.child_frame_id=native_parent_;
      fixed.transform.rotation.w=1;
      static_tf_->sendTransform(fixed);
    }
    subscription_ = create_subscription<nav_msgs::msg::Odometry>("/localization/imu_odometry",
        rclcpp::QoS(100), [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { receive(*m); });
    RCLCPP_INFO(get_logger(), "Body odometry ready for enriched Point-LIO input; model-derived mount, no republishing timer.");
  }

 private:
  void receive(const nav_msgs::msg::Odometry &m) {
    try {
      const int64_t now = get_clock()->now().nanoseconds();
      if (last_clock_>0 && now<last_clock_) clock_rewound_.store(true);
      last_clock_=now;
      if (clock_rewound_.load()) throw std::invalid_argument("clock rewound; restart full localization bringup");
      if (m.header.stamp.sec<0 || m.header.stamp.nanosec>=1000000000u)
        throw std::invalid_argument("invalid timestamp");
      const int64_t stamp = rclcpp::Time(m.header.stamp).nanoseconds();
      if (m.header.frame_id!=native_parent_ || m.child_frame_id!=native_child_)
        throw std::invalid_argument("unexpected enriched input frames");
      if (now<=0 || stamp<=0 || stamp<=last_stamp_ ||
          static_cast<double>(now-stamp)>max_age_*1e9 ||
          static_cast<double>(stamp-now)>future_tolerance_*1e9)
        throw std::invalid_argument("stale, future, duplicate or regressing estimate");
      rl::Estimate input;
      const auto &p=m.pose.pose.position; const auto &q=m.pose.pose.orientation;
      input.position << p.x,p.y,p.z;
      input.orientation=Eigen::Quaterniond(q.w,q.x,q.y,q.z);
      const auto &v=m.twist.twist.linear; const auto &w=m.twist.twist.angular;
      input.twist << v.x,v.y,v.z,w.x,w.y,w.z;
      for (int i=0;i<6;++i) for (int j=0;j<6;++j) {
        input.pose_covariance(i,j)=m.pose.covariance[6*i+j];
        input.twist_covariance(i,j)=m.twist.covariance[6*i+j];
      }
      const auto out=rl::to_body(input,imu_T_base_);
      nav_msgs::msg::Odometry message;
      message.header=m.header; message.header.frame_id=parent_; message.child_frame_id=child_;
      auto &position=message.pose.pose.position;
      position.x=out.position.x();position.y=out.position.y();position.z=out.position.z();
      auto &orientation=message.pose.pose.orientation;
      orientation.x=out.orientation.x();orientation.y=out.orientation.y();
      orientation.z=out.orientation.z();orientation.w=out.orientation.w();
      auto &linear=message.twist.twist.linear; auto &angular=message.twist.twist.angular;
      linear.x=out.twist(0);linear.y=out.twist(1);linear.z=out.twist(2);
      angular.x=out.twist(3);angular.y=out.twist(4);angular.z=out.twist(5);
      for (int i=0;i<6;++i) for (int j=0;j<6;++j) {
        message.pose.covariance[6*i+j]=out.pose_covariance(i,j);
        message.twist.covariance[6*i+j]=out.twist_covariance(i,j);
      }
      geometry_msgs::msg::TransformStamped transform;
      transform.header=message.header;transform.child_frame_id=child_;
      transform.transform.translation.x=position.x;transform.transform.translation.y=position.y;
      transform.transform.translation.z=position.z;transform.transform.rotation=orientation;
      publisher_->publish(message);tf_->sendTransform(transform);
      last_stamp_=stamp;
      if (!rejection_.empty()) {
        RCLCPP_INFO(get_logger(), "Body odometry input restored.");rejection_.clear();
      }
    } catch (const std::invalid_argument &error) {
      if (rejection_!=error.what()) {
        rejection_=error.what();RCLCPP_WARN(get_logger(), "Body odometry unavailable: %s", error.what());
      }
    }
  }
  std::string parent_,child_,native_parent_,native_child_,rejection_;
  double max_age_,future_tolerance_;
  int64_t last_stamp_=0,last_clock_=0;
  std::atomic<bool> clock_rewound_{false};
  rclcpp::JumpHandler::SharedPtr clock_jump_;
  Eigen::Isometry3d imu_T_base_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
};

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  int result=0;
  try { rclcpp::spin(std::make_shared<BodyOdometry>()); }
  catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("rover_body_odometry"), "%s",error.what());result=1;
  }
  rclcpp::shutdown();return result;
}
