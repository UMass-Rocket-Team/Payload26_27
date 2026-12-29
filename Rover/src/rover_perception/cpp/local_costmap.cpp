// Lifecycle host for stock Nav2 layers. Clock dispatch, ingress validation,
// observation callbacks and guarded updates are serialized by the main executor.
#include "rover_perception/cloud_preprocessing.hpp"
#include "rover_perception/perception_health.hpp"
#include <csignal>
#include <chrono>
#include <deque>
#include <memory>
#include <thread>
#include <lifecycle_msgs/msg/state.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <rclcpp/rclcpp.hpp>
#include "rover_map_bridge/layers.hpp"

namespace rp = rover_perception;
namespace {
volatile std::sig_atomic_t stopping = 0;
void stop(int) { stopping = 1; }
}

class LocalCostmap : public nav2_costmap_2d::Costmap2DROS {
  using Snapshot = rover_map_bridge::msg::Snapshot;
 public:
  LocalCostmap() : Costmap2DROS(rclcpp::NodeOptions().use_clock_thread(false)) {
    warning_ = declare_parameter<double>("health.warning_sec", .3);
    unavailable_ = declare_parameter<double>("health.unavailable_sec", .5);
    max_age_ = declare_parameter<double>("health.max_observation_age_sec", .3);
    future_ = declare_parameter<double>("health.future_tolerance_sec", .05);
    range_ = declare_parameter<double>("health.range_max_m", 10.);
    range_min_ = declare_parameter<double>("health.range_min_m", .05);
    sensor_ = declare_parameter<std::string>("health.sensor_frame", "lidar_link");
    if (!std::isfinite(max_age_) || max_age_ <= 0 || max_age_ > warning_ ||
        !std::isfinite(future_) || future_ < 0 || !std::isfinite(range_) ||
        !std::isfinite(range_min_) || range_min_ <= 0 || range_ <= range_min_ || sensor_.empty())
      throw std::invalid_argument("Invalid costmap observation health configuration");
    health_ = std::make_unique<rp::Health>("perception/costmap", warning_, unavailable_);
    health_->require("observation"); health_->require("localization_tf"); health_->require("update");
    output_ = std::make_unique<rp::HealthOutput>(*this);
    status_pub_ = rclcpp::create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      *this, "/perception/costmap_status", rclcpp::QoS(1));
    snapshot_pub_ = rclcpp::create_publisher<Snapshot>(*this, "/perception/map_snapshot", rclcpp::QoS(1));
    for (int i = 0; i < 2; ++i) {
      const std::string role = i ? "clearing" : "marking";
      gated_[i] = rclcpp::create_publisher<sensor_msgs::msg::PointCloud2>(
        *this, "/perception/costmap_input/"+role, rclcpp::SensorDataQoS().keep_last(32));
      input_[i] = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/perception/"+(i ? std::string("clearing") : std::string("obstacle"))+"_points",
        rclcpp::SensorDataQoS().keep_last(1),
        [this, i](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) { receive(cloud, i); });
    }
    rcl_jump_threshold_t threshold{}; threshold.min_backward.nanoseconds = -1;
    jump_ = get_clock()->create_jump_callback(nullptr, [this](const rcl_time_jump_t &jump) {
      if (jump.delta.nanoseconds < 0) health_->rewind();
    }, threshold);
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] { tick(); });
  }

  nav2_util::CallbackReturn on_configure(const rclcpp_lifecycle::State &state) override {
    const auto result = Costmap2DROS::on_configure(state);
    if (result != nav2_util::CallbackReturn::SUCCESS) return result;
    // The stock message filters keep their callback group/executor, but its
    // callbacks now run serially in tick(), before the actual layer update.
    // NodeThread starts asynchronously. Wait until spin has begun so its
    // destructor's cancel cannot race ahead of spin and then join forever.
    while (!executor_->is_spinning()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    executor_thread_.reset();
    marking_layer_.reset();
    for (const auto &plugin : *layered_costmap_->getPlugins()) {
      if (auto layer = std::dynamic_pointer_cast<rover_map_bridge::AuditedObstacleLayer>(plugin))
        marking_layer_ = layer;
    }
    if (!std::isfinite(map_update_frequency_) || map_update_frequency_ <= 0 || map_update_frequency_ > 50 ||
        !std::isfinite(map_publish_frequency_) || map_publish_frequency_ <= 0 ||
        map_publish_frequency_ > map_update_frequency_)
      throw std::invalid_argument("Invalid costmap update/publication frequency");
    for (const auto *source : {"marking", "clearing"}) {
      const std::string prefix = std::string("obstacle_layer.")+source+".";
      const auto persistence = get_parameter(prefix+"observation_persistence").as_double();
      const auto expected = get_parameter(prefix+"expected_update_rate").as_double();
      if (!std::isfinite(persistence) || persistence <= 0 || persistence > max_age_ ||
          !std::isfinite(expected) || expected <= 0 || expected > warning_)
        throw std::invalid_argument("Stock observation buffering exceeds freshness bounds");
    }
    if (get_parameter("obstacle_layer.marking.topic").as_string() != "/perception/costmap_input/marking" ||
        get_parameter("obstacle_layer.clearing.topic").as_string() != "/perception/costmap_input/clearing")
      throw std::invalid_argument("Costmap sources must use guarded ingress topics");
    return result;
  }

  nav2_util::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override {
    // Unlike the stock blocking activation, prerequisites are reported by the
    // wall-clock health monitor. No ROS-time wait can hang a paused startup.
    footprint_pub_->on_activate(); costmap_publisher_->on_activate();
    for (auto &publisher : layer_publishers_) publisher->on_activate();
    for (auto &plugin : *layered_costmap_->getPlugins()) plugin->activate();
    stopped_ = false; stop_updates_ = false; active_ = true;
    active_ros_ = now().nanoseconds();
    epoch_ = rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds();
    generation_ = 0;
    initialized_ = false;
    pending_[0].clear();
    pending_[1].clear();
    forwarded_stamp_[0] = forwarded_stamp_[1] = 0;
    last_forwarded_ = -INFINITY;
    revoke_snapshot();
    dyn_params_handler = add_on_set_parameters_callback([](const auto &) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = false; result.reason = "Restart perception to change its validated configuration";
      return result;
    });
    publish_grid();  // The startup grid is display-only until a guarded update completes.
    return nav2_util::CallbackReturn::SUCCESS;
  }

  nav2_util::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override {
    active_ = false;
    revoke_snapshot();
    remove_on_set_parameters_callback(dyn_params_handler.get()); dyn_params_handler.reset();
    stop();
    footprint_pub_->on_deactivate(); costmap_publisher_->on_deactivate();
    for (auto &publisher : layer_publishers_) publisher->on_deactivate();
    return nav2_util::CallbackReturn::SUCCESS;
  }

  // Preserve D's tested Jazzy callback group destruction order.
  void release_callback_group() {
    executor_thread_.reset();
    if (executor_ && callback_group_) executor_->remove_callback_group(callback_group_);
    callback_group_.reset(); executor_.reset();
  }

 private:
  void revoke_snapshot() {
    Snapshot message;
    message.epoch = epoch_;
    message.generation = ++generation_;
    snapshot_pub_->publish(message);
    snapshot_valid_ = false;
  }

  void publish_snapshot(const geometry_msgs::msg::PoseStamped &pose, const rclcpp::Time &update,
                        int64_t buffered_stamp) {
    if (!marking_layer_ || !isCurrent() || health_->status().level != diagnostic_msgs::msg::DiagnosticStatus::OK ||
        buffered_stamp <= active_ros_ || buffered_stamp != forwarded_stamp_[0] ||
        buffered_stamp != marking_layer_->latestMarkingStamp()) {
      if (snapshot_valid_) revoke_snapshot();
      return;
    }
    Snapshot message;
    message.epoch = epoch_;
    message.generation = ++generation_;
    message.valid = true;
    message.update_stamp = update;
    message.observation_stamp = rclcpp::Time(buffered_stamp, get_clock()->get_clock_type());
    message.pose = pose;
    message.base_frame = robot_base_frame_;
    {
      auto *grid = getCostmap();
      std::lock_guard lock(*grid->getMutex());
      message.width = grid->getSizeInCellsX();
      message.height = grid->getSizeInCellsY();
      message.resolution = grid->getResolution();
      message.origin_x = grid->getOriginX();
      message.origin_y = grid->getOriginY();
      message.padded_footprint = padded_footprint_;
      const auto *cells = grid->getCharMap();
      message.cells.assign(cells, cells + size_t(message.width) * message.height);
    }
    snapshot_pub_->publish(message);
    snapshot_valid_ = true;
  }

  void receive(sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud, int source) {
    health_->clock(now().nanoseconds());
    if (!active_ || health_->rewound()) return;
    auto reject = [&](const std::string &reason) {
      ++rejected_; health_->fault(reason); report();
    };
    rp::Layout layout;
    const auto schema = rp::validate_cloud(*cloud, layout);
    if (!schema.empty()) { reject("observation_"+schema); return; }
    if (cloud->header.frame_id != sensor_) { reject("observation_wrong_frame"); return; }
    if (cloud->header.stamp.sec < 0 || cloud->header.stamp.nanosec >= 1000000000) {
      reject("observation_invalid_stamp"); return;
    }
    const rclcpp::Time stamp(cloud->header.stamp, get_clock()->get_clock_type());
    const double age = (now()-stamp).seconds();
    if (stamp.nanoseconds() <= 0 || now().nanoseconds() <= 0 || age > max_age_ || age < -future_ ||
        stamp.nanoseconds() <= last_stamp_[source]) {
      reject("observation_stale_future_or_nonincreasing"); return;
    }
    if (layout.count) {
      const auto scan = rp::preprocess(*cloud, Eigen::Isometry3d::Identity(), {}, range_min_, range_, 0.);
      if (!scan.valid || scan.counts.retained != layout.count) { reject("observation_invalid_points"); return; }
    }
    // A valid empty C output is a real processed observation. No invented stamps.
    last_stamp_[source] = stamp.nanoseconds();
    if (!source) { last_ingress_ = rp::Health::steady(); ++ingress_; }
    pending_[source].push_back({cloud, ingress_});
    if (pending_[source].size() > 32) {
      pending_[source].pop_front(); ++rejected_; health_->fault("bounded_observation_queue_overflow");
    }
  }

  void publish_grid() {
    costmap_publisher_->updateBounds(0, getCostmap()->getSizeInCellsX(), 0, getCostmap()->getSizeInCellsY());
    costmap_publisher_->publishCostmap();
    last_grid_ = rp::Health::steady();
  }

  bool localization_pose(geometry_msgs::msg::PoseStamped &pose) {
    try {
      const auto transform = tf_buffer_->lookupTransform(global_frame_, robot_base_frame_, tf2::TimePointZero);
      const auto stamp = rclcpp::Time(transform.header.stamp, get_clock()->get_clock_type());
      const auto age = (now()-stamp).seconds();
      health_->values["localization_acquisition_age_sec"] = std::to_string(age);
      if (stamp.nanoseconds() > last_pose_observed_stamp_) {
        health_->seen("localization_tf"); last_pose_observed_stamp_ = stamp.nanoseconds();
      }
      const auto &t = transform.transform.translation;
      const auto &q = transform.transform.rotation;
      const Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
      if (stamp.nanoseconds() <= 0 || age > max_age_ || age < -future_ ||
          !Eigen::Vector3d(t.x,t.y,t.z).allFinite() || !rotation.coeffs().allFinite() ||
          std::abs(rotation.norm()-1.) > 1e-6) return false;
      pose.header = transform.header;
      pose.pose.position.x = t.x; pose.pose.position.y = t.y; pose.pose.position.z = t.z;
      pose.pose.orientation = q;
      return true;
    } catch (const tf2::TransformException &) { return false; }
  }

  void tick() {
    const auto ros_now = now();
    health_->clock(ros_now.nanoseconds());
    if (active_ && !health_->rewound()) {
      for (int source = 0; source < 2; ++source) {
       for (auto it = pending_[source].begin(); it != pending_[source].end();) {
        const auto stamp = rclcpp::Time(it->cloud->header.stamp, get_clock()->get_clock_type());
        const double age = (ros_now-stamp).seconds();
        if (age > max_age_ || age < -future_ || stamp.nanoseconds() <= forwarded_stamp_[source]) {
          ++rejected_; health_->fault("observation_expired_waiting_for_tf"); it = pending_[source].erase(it);
        } else if (tf_buffer_->canTransform(global_frame_, sensor_, stamp, rclcpp::Duration::from_seconds(0))) {
          gated_[source]->publish(*it->cloud);
          forwarded_stamp_[source] = stamp.nanoseconds();
          if (!source) {
            forwarded_ = it->sequence; last_forwarded_ = rp::Health::steady();
            health_->values["last_observation_stamp_ns"] = std::to_string(stamp.nanoseconds());
            health_->values["observation_tf"] = "available_at_acquisition";
          }
          it = pending_[source].erase(it);
        } else {
          health_->values["observation_tf"] = "waiting_within_acquisition_age_budget";
          ++it;
        }
       }
      }
      // MessageFilter callbacks actually fill the stock ObservationBuffers here.
      executor_->spin_some(std::chrono::milliseconds(2));
      const double steady = rp::Health::steady();
      const bool fresh = health_->age("clock_progress") < warning_ &&
        steady-last_forwarded_ < warning_ && forwarded_stamp_[0] > 0 &&
        (ros_now.nanoseconds()-forwarded_stamp_[0])*1e-9 <= max_age_;
      geometry_msgs::msg::PoseStamped pose;
      const bool pose_valid = localization_pose(pose);
      health_->values["localization_tf_valid"] = pose_valid ? "true" : "false";
      health_->values["last_update_blocker"] = !pose_valid ? "missing_or_stale_localization_tf" :
        fresh ? "none" : "no_fresh_observation";
      // A forwarded cloud can still be in DDS when spin_some returns. Wait for
      // the marking buffer rather than publishing an unconfirmed generation.
      const bool due = fresh && steady-last_update_attempt_ >= 1./map_update_frequency_;
      const auto buffered_stamp = due && marking_layer_ ? marking_layer_->latestMarkingStamp() : 0;
      if (due && (!marking_layer_ || buffered_stamp == forwarded_stamp_[0])) {
        last_update_attempt_ = steady;
        // E's acquisition-age bound also gates the latest localization pose.
        // Nav2 transform_tolerance is a lookup WAIT budget, not a pose-age bound.
        if (pose_valid) {
          // Use the already validated pose exactly once. Counting a call to
          // updateMap() would also count its silent getRobotPose failure path.
          const auto &p = pose.pose.position;
          const auto yaw = tf2::getYaw(pose.pose.orientation);
          layered_costmap_->updateMap(p.x, p.y, yaw);
          health_->values["last_update_ros_ns"] = std::to_string(ros_now.nanoseconds());
          health_->values["last_pose_stamp_ns"] = std::to_string(rclcpp::Time(pose.header.stamp).nanoseconds());
          health_->values["update_ms"] = std::to_string((rp::Health::steady()-steady)*1000);
          geometry_msgs::msg::PolygonStamped footprint;
          footprint.header = pose.header;
          nav2_costmap_2d::transformFootprint(p.x, p.y, yaw, padded_footprint_, footprint);
          footprint_pub_->publish(footprint);
          initialized_ = true;
          ++updates_; health_->seen("update");
          // After activation's initial grace interval, stock isCurrent can only
          // be true if a real observation reached its marking buffer recently.
          if (forwarded_ > audited_ && ros_now.nanoseconds()-active_ros_ > warning_*1e9 && isCurrent()) {
            audited_ = forwarded_; ++observations_;
            health_->seen("observation"); health_->recovered();
          }
          publish_snapshot(pose, ros_now, buffered_stamp);
        }
      }
      if (snapshot_valid_ && (!fresh || !pose_valid)) revoke_snapshot();
      // Keep the initial grid available through transient durability;
      // do not repeatedly stamp an uninitialized, uncentered window as current.
      if (initialized_ && rp::Health::steady()-last_grid_ >= 1./map_publish_frequency_) publish_grid();
    }
    report();
  }

  void report() {
    if (snapshot_valid_ && (!active_ || health_->status().level != diagnostic_msgs::msg::DiagnosticStatus::OK))
      revoke_snapshot();
    health_->values["ingress_total"] = std::to_string(ingress_);
    health_->values["observations_total"] = std::to_string(observations_);
    health_->values["updates_total"] = std::to_string(updates_);
    health_->values["rejected_total"] = std::to_string(rejected_);
    health_->values["ingress_age_sec"] = std::to_string(rp::Health::steady()-last_ingress_);
    health_->values["forwarded_age_sec"] = std::to_string(rp::Health::steady()-last_forwarded_);
    auto status = health_->status();
    output_->publish(status, now());
    if (rp::Health::steady()-last_status_ >= .05) {
      diagnostic_msgs::msg::DiagnosticArray message;
      message.header.stamp = now(); message.status.push_back(status); status_pub_->publish(message);
      last_status_ = rp::Health::steady();
    }
  }

  bool active_ = false;
  bool snapshot_valid_ = false;
  uint64_t epoch_ = 0, generation_ = 0;
  std::shared_ptr<rover_map_bridge::AuditedObstacleLayer> marking_layer_;
  rclcpp::Publisher<Snapshot>::SharedPtr snapshot_pub_;
  double warning_, unavailable_, max_age_, future_, range_, range_min_;
  double last_ingress_ = -INFINITY, last_forwarded_ = -INFINITY, last_update_attempt_ = 0, last_grid_ = 0, last_status_ = 0;
  std::string sensor_;
  std::int64_t active_ros_ = 0, forwarded_stamp_[2] = {0,0}, last_stamp_[2] = {0,0};
  std::int64_t last_pose_observed_stamp_ = 0;
  std::uint64_t ingress_ = 0, forwarded_ = 0, audited_ = 0, observations_ = 0, updates_ = 0, rejected_ = 0;
  std::unique_ptr<rp::Health> health_;
  std::unique_ptr<rp::HealthOutput> output_;
  rclcpp::JumpHandler::SharedPtr jump_;
  rclcpp::TimerBase::SharedPtr timer_;
  struct Pending { sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud; std::uint64_t sequence; };
  std::deque<Pending> pending_[2];
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr input_[2];
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr gated_[2];
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, stop); std::signal(SIGTERM, stop);
  int code = 0;
  try {
    auto node = std::make_shared<LocalCostmap>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    while (rclcpp::ok() && !stopping) {
      executor.spin_some(std::chrono::milliseconds(5));
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (node->get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) node->deactivate();
    if (node->get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) node->cleanup();
    node->release_callback_group();
    executor.remove_node(node->get_node_base_interface()); node.reset();
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("local_costmap"), "%s", e.what()); code = 1;
  }
  rclcpp::shutdown(); return code;
}
