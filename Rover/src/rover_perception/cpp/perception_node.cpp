#include "rover_perception/cloud_preprocessing.hpp"
#include "rover_perception/classification.hpp"
#include "rover_perception/perception_health.hpp"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <stdexcept>
#include <thread>

namespace rp = rover_perception;
using Steady = std::chrono::steady_clock;

class PerceptionNode : public rclcpp::Node {
 public:
  PerceptionNode() : Node("rover_perception", rclcpp::NodeOptions().use_clock_thread(false)) {
    sensor_frame_ = parameter<std::string>("sensor_frame", "lidar_link");
    body_frame_ = parameter<std::string>("body_frame", "base_link");
    support_height_ = parameter<double>("ground.support_height_m", 0.);
    const auto ground_frame = parameter<std::string>("ground.frame", "");
    if (ground_frame != body_frame_ || !std::isfinite(support_height_) || support_height_ <= 0)
      throw std::invalid_argument("Model-derived ground support in the body frame is required");
    minimum_ = parameter<double>("range_min_m", .05);
    maximum_ = parameter<double>("range_max_m", 10.);
    padding_ = parameter<double>("self_padding_m", .001);
    timeout_ = parameter<double>("tf_timeout_sec", .05);
    max_age_ = parameter<double>("max_scan_age_sec", .3);
    future_ = parameter<double>("future_tolerance_sec", .05);
    const auto warning = parameter<double>("health.warning_sec", .3);
    health_ = std::make_unique<rp::Health>("perception/pipeline", warning,
      parameter<double>("health.unavailable_sec", .5));
    if (max_age_ > warning) throw std::invalid_argument("Acquisition age exceeds health warning timeout");
    for (const auto *stage : {"raw_receipt", "valid_processing", "costmap_observation", "costmap_update"})
      health_->require(stage);
    health_output_ = std::make_unique<rp::HealthOutput>(*this);
    rcl_jump_threshold_t threshold{};
    threshold.min_backward.nanoseconds = -1;
    clock_jump_ = get_clock()->create_jump_callback(nullptr, [this](const rcl_time_jump_t &jump) {
      if (jump.delta.nanoseconds < 0) health_->rewind();
    }, threshold);
    const bool debug_cloud = parameter<bool>("publish_filtered", false);
    const bool debug_stats = parameter<bool>("publish_stats", false);
    const bool debug_categories = parameter<bool>("publish_categories", false);
    classifier_.ground_tolerance_m = parameter<double>("ground_tolerance_m", .005);
    classifier_.traversable_height_m = parameter<double>("traversable_height_m", .015);
    classifier_.support_radius_m = parameter<double>("support_radius_m", .04);
    const auto minimum_support = parameter<std::int64_t>("minimum_obstacle_support", 2);
    if (minimum_support < 2) throw std::invalid_argument("Require >=2 distinct obstacle-support points");
    classifier_.minimum_support = static_cast<std::size_t>(minimum_support);
    rp::validate_classifier(classifier_);
    if (sensor_frame_.empty() || body_frame_.empty() || sensor_frame_ == body_frame_ ||
        !std::isfinite(minimum_) || !std::isfinite(maximum_) || minimum_ <= 0 || maximum_ <= minimum_ ||
        !std::isfinite(padding_) || padding_ < 0 || !std::isfinite(timeout_) || timeout_ < 0 ||
        !std::isfinite(max_age_) || max_age_ <= 0 || !std::isfinite(future_) || future_ < 0)
      throw std::invalid_argument("Invalid frames, ranges, padding or timing parameters");
    const auto ids = parameter<std::vector<std::string>>("geometry.ids", {});
    if (ids.empty()) throw std::invalid_argument("Model-derived geometry is required");
    for (const auto &id : ids) {
      rp::Volume v;
      const auto prefix = "geometry."+id+".";
      v.frame = parameter<std::string>(prefix+"frame", "");
      const auto shape = parameter<std::string>(prefix+"shape", "");
      if (shape == "box") v.shape = rp::Shape::Box;
      else if (shape == "cylinder") v.shape = rp::Shape::Cylinder;
      else if (shape == "sphere") v.shape = rp::Shape::Sphere;
      else throw std::invalid_argument("Unsupported model shape: "+shape);
      const auto d = parameter<std::vector<double>>(prefix+"dimensions", {});
      const auto t = parameter<std::vector<double>>(prefix+"translation", {});
      const auto r = parameter<std::vector<double>>(prefix+"rotation", {});
      if (d.size() != 3 || t.size() != 3 || r.size() != 9)
        throw std::invalid_argument("Invalid model volume parameter sizes");
      for (int i = 0; i < 3; ++i) {
        v.dimensions[i] = d[i];
        v.link_from_volume.translation()[i] = t[i];
        for (int j = 0; j < 3; ++j) v.link_from_volume.linear()(i,j) = r[3*i+j];
      }
      rp::validate_volume(v);
      volumes_.push_back(v);
    }
    buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
    if (debug_cloud) cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/perception/filtered_points", rclcpp::SensorDataQoS().keep_last(1));
    if (debug_stats) stats_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/perception/preprocessing_stats", rclcpp::SensorDataQoS().keep_last(10));
    obstacle_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/perception/obstacle_points", rclcpp::SensorDataQoS().keep_last(1));
    clearing_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/perception/clearing_points", rclcpp::SensorDataQoS().keep_last(1));
    if (debug_categories) {
      for (const auto &[category,name] : std::map<rp::Category,std::string>{
          {rp::Category::Unknown,"unknown"},{rp::Category::Ground,"ground"},
          {rp::Category::Traversable,"traversable"},{rp::Category::Unconfirmed,"unconfirmed"}})
        category_pubs_[category] = create_publisher<sensor_msgs::msg::PointCloud2>(
          "/perception/"+name+"_points", rclcpp::SensorDataQoS().keep_last(1));
    }
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/lidar/points", rclcpp::SensorDataQoS().keep_last(1),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr c) { receive(*c); });
    costmap_health_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/perception/costmap_status", rclcpp::QoS(1),
      [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
        if (message->status.size() != 1 || message->status[0].name != "perception/costmap") return;
        if (message->header.stamp.sec < 0 || message->header.stamp.nanosec >= 1000000000) return;
        const auto report_stamp = rclcpp::Time(message->header.stamp, get_clock()->get_clock_type());
        const auto transit = (get_clock()->now()-report_stamp).seconds();
        if (health_->rewound() || report_stamp.nanoseconds() <= 0 || transit > max_age_ || transit < -future_) return;
        const auto &s = message->status[0];
        std::map<std::string, std::string> fields;
        for (const auto &v : s.values) fields[v.key] = v.value;
        for (const auto &v : s.values) {
          // Heartbeats and republished maps do not refresh evidence ages.
          if (v.key == "observations_total" && v.value != costmap_observations_) {
            update_costmap_age("costmap_observation", fields["observation_age_sec"], v.value,
              costmap_observations_, transit);
            costmap_observations_ = v.value;
          }
          if (v.key == "updates_total" && v.value != costmap_updates_) {
            update_costmap_age("costmap_update", fields["update_age_sec"], v.value, costmap_updates_, transit);
            costmap_updates_ = v.value;
          }
        }
        costmap_reason_ = s.level == s.OK ? "" : s.message;
        costmap_level_ = s.level;
        health_->values["costmap_reason"] = s.message;
        publish_health();
      });
    pipeline_status_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/perception/pipeline_status", rclcpp::QoS(1));
    health_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] { publish_health(); });
    RCLCPP_INFO(get_logger(), "LiDAR preprocessing ready; %zu volumes, range %.3f-%.3f m, nominal ground z=%.6f m",
                volumes_.size(), minimum_, maximum_, -support_height_);
  }

 private:
  void update_costmap_age(const std::string &stage, const std::string &age, const std::string &counter,
                          const std::string &previous, double transit) {
    try {
      if (!previous.empty() && std::stoull(counter) > std::stoull(previous))
        health_->seen_age(stage, std::stod(age)+std::max(0., transit));
    } catch (const std::exception &) {}  // Malformed reports never refresh prerequisites.
  }
  template<typename T> T parameter(const std::string &name, const T &value) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, value, descriptor);
  }

  Eigen::Isometry3d transform(const std::string &source, const rclcpp::Time &stamp,
                             Steady::time_point deadline) {
    if (source == body_frame_) return Eigen::Isometry3d::Identity();
    // ROS-time timeout loops can stop advancing when Gazebo is paused. Poll
    // without a ROS-time wait and enforce the shared steady-clock deadline.
    while (!buffer_->canTransform(body_frame_, source, stamp, rclcpp::Duration::from_seconds(0))) {
      if (Steady::now() >= deadline || !rclcpp::ok())
        throw std::runtime_error("Measurement-time TF deadline");
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    const auto tf = buffer_->lookupTransform(body_frame_, source, stamp);
    const auto &t = tf.transform.translation;
    const auto &q = tf.transform.rotation;
    Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    if (!rotation.coeffs().allFinite() || std::abs(rotation.norm()-1) > 1e-6)
      throw std::runtime_error("Invalid TF rotation");
    Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
    result.linear() = rotation.toRotationMatrix();
    result.translation() = Eigen::Vector3d(t.x,t.y,t.z);
    if (!result.matrix().allFinite()) throw std::runtime_error("Nonfinite TF");
    return result;
  }

  void receive(const sensor_msgs::msg::PointCloud2 &cloud) {
    const auto start = Steady::now();
    timings_.clear();
    classification_ = rp::Classification();
    ++received_;
    health_->values["raw_frame"] = cloud.header.frame_id;
    health_->seen("raw_receipt");
    health_->clock(get_clock()->now().nanoseconds());
    rp::Scan scan;
    scan.header = cloud.header;
    double tf_ms = 0, filter_ms = 0;
    auto reject = [&](const std::string &reason) {
      scan.valid = false;
      scan.reason = reason;
      scan.ground.valid = false;
      classification_ = rp::Classification();
      ++invalid_;
      health_->fault(reason);
      health_->values["last_rejection"] = reason;
      health_->values["classification_valid"] = "false";
      health_->values["ground_reference_valid"] = "false";
      health_->values["input_points"] = std::to_string(scan.counts.input);
      const auto &c = scan.counts;
      health_->values["valid_point_ratio"] = c.input &&
        c.nonfinite+c.below_min+c.above_max+c.self+c.retained == c.input ?
        std::to_string(double(c.input-c.nonfinite-c.below_min-c.above_max)/c.input) : "not_evaluated";
      report(scan, start, tf_ms, filter_ms);
      publish_health();
    };
    if (health_->rewound()) { reject("clock_rewound_restart_full_bringup"); return; }
    rp::Layout layout;
    const auto schema = rp::validate_cloud(cloud, layout);
    if (!schema.empty()) { reject(schema); return; }
    scan.counts.input = layout.count;
    if (cloud.header.frame_id != sensor_frame_) { reject("wrong_sensor_frame"); return; }
    if (layout.count == 0) { reject("empty_raw"); return; }
    if (cloud.header.stamp.nanosec >= 1000000000 || cloud.header.stamp.sec < 0) {
      reject("invalid_stamp"); return;
    }
    const rclcpp::Time stamp(cloud.header.stamp, get_clock()->get_clock_type());
    const auto now = get_clock()->now();
    const double age = (now-stamp).seconds();
    if (stats_pub_) timings_["arrival_age_ms"] = age*1000;
    if (stamp.nanoseconds() <= 0 || now.nanoseconds() <= 0 || age > max_age_ || age < -future_ ||
        stamp.nanoseconds() <= last_stamp_ns_) {
      ++stamp_rejected_;
      reject("stale_future_or_nonincreasing_stamp"); return;
    }
    last_stamp_ns_ = stamp.nanoseconds();
    const auto tf_start = Steady::now();
    try {
      // One total wall-time TF wait budget for the entire scan, not per link.
      const auto deadline = tf_start+std::chrono::duration_cast<Steady::duration>(
        std::chrono::duration<double>(timeout_));
      std::map<std::string, Eigen::Isometry3d> transforms;
      auto lookup = [&](const std::string &source) {
        const auto began = Steady::now();
        try {
          const auto result = transform(source, stamp, deadline);
          if (stats_pub_) timings_["tf_wait_"+source+"_ms"] =
            std::chrono::duration<double,std::milli>(Steady::now()-began).count();
          return result;
        } catch (const std::exception &) {
          if (stats_pub_) {
            timings_["tf_failed_"+source] = 1;
            timings_["tf_wait_"+source+"_ms"] =
              std::chrono::duration<double,std::milli>(Steady::now()-began).count();
            // Latest TF is observed only for diagnostics, never substituted
            // for the missing acquisition-time transform.
            try {
              const auto latest = buffer_->lookupTransform(body_frame_, source,
                rclcpp::Time(0, 0, get_clock()->get_clock_type()));
              timings_["tf_latest_lag_"+source+"_ms"] =
                (stamp-rclcpp::Time(latest.header.stamp, get_clock()->get_clock_type())).seconds()*1000;
            } catch (const std::exception &) {}
          }
          throw;
        }
      };
      transforms.emplace(sensor_frame_, lookup(sensor_frame_));
      std::vector<rp::ResolvedVolume> resolved;
      resolved.reserve(volumes_.size());
      for (const auto &v : volumes_) {
        if (!transforms.count(v.frame)) transforms.emplace(v.frame, lookup(v.frame));
        resolved.push_back({v, (transforms.at(v.frame)*v.link_from_volume).inverse()});
      }
      tf_ms = std::chrono::duration<double,std::milli>(Steady::now()-tf_start).count();
      const auto filter_start = Steady::now();
      scan = rp::preprocess(cloud, transforms.at(sensor_frame_), resolved, minimum_, maximum_, padding_);
      filter_ms = std::chrono::duration<double,std::milli>(Steady::now()-filter_start).count();
    } catch (const std::exception &) {
      tf_ms = std::chrono::duration<double,std::milli>(Steady::now()-tf_start).count();
      ++tf_rejected_;
      reject("missing_or_invalid_acquisition_tf"); return;
    }
    ++processed_;
    if (!scan.valid) { reject(scan.reason); return; }
    scan.ground = rp::fixed_ground_reference(support_height_, body_frame_, scan.header);
    const auto classification_start = Steady::now();
    classification_ = rp::classify(scan,classifier_,body_frame_);
    if (stats_pub_) timings_["classification_ms"] =
      std::chrono::duration<double,std::milli>(Steady::now()-classification_start).count();
    if (!classification_.valid) { reject(classification_.reason); return; }
    const auto post_filter_start = Steady::now();
    const auto finished = get_clock()->now();
    if (stats_pub_) timings_["after_filter_age_ms"] = (finished-stamp).seconds()*1000;
    if (finished < now || (finished-stamp).seconds() < -future_) {
      reject("clock_changed_after_processing"); return;
    }
    if ((finished-stamp).seconds() > max_age_) { reject("stale_after_processing"); return; }
    if (stats_pub_) timings_["post_filter_ms"] =
      std::chrono::duration<double,std::milli>(Steady::now()-post_filter_start).count();
    if (health_->rewound()) { reject("clock_rewound_restart_full_bringup"); return; }
    if (std::chrono::duration<double>(Steady::now()-start).count() > max_age_) {
      reject("processing_wall_deadline"); return;
    }
    const auto publish_start = Steady::now();
    obstacle_pub_->publish(rp::classified_cloud(cloud,scan,classification_,rp::Category::Obstacle));
    // C's height labels do not prove that a complete costmap column is free.
    // Publish no clearing rays until D validates pass-over/occlusion semantics.
    rp::Scan no_clearing;
    no_clearing.valid = true; no_clearing.header = scan.header;
    clearing_pub_->publish(rp::filtered_cloud(cloud,no_clearing));
    for (const auto &[category,publisher] : category_pubs_)
      publisher->publish(rp::classified_cloud(cloud,scan,classification_,category));
    if (stats_pub_) timings_["classification_publish_ms"] =
      std::chrono::duration<double,std::milli>(Steady::now()-publish_start).count();
    const auto filtered_publish_start = Steady::now();
    if (cloud_pub_) cloud_pub_->publish(rp::filtered_cloud(cloud, scan));
    if (stats_pub_) {
      timings_["filtered_publish_ms"] = std::chrono::duration<double,std::milli>(Steady::now()-filtered_publish_start).count();
      timings_["after_debug_publish_age_ms"] = (get_clock()->now()-stamp).seconds()*1000;
    }
    health_->recovered();
    health_->seen("valid_processing");
    health_->values["last_valid_stamp_ns"] = std::to_string(stamp.nanoseconds());
    health_->values["acquisition_age_sec"] = std::to_string((finished-stamp).seconds());
    health_->values["processing_ms"] = std::to_string(
      std::chrono::duration<double,std::milli>(Steady::now()-start).count());
    health_->values["valid_point_ratio"] = std::to_string(scan.counts.input ?
      double(scan.counts.input-scan.counts.nonfinite-scan.counts.below_min-scan.counts.above_max)/scan.counts.input : 0);
    health_->values["ground_reference"] = "nominal_body_plane; no_pitch_roll_compensation";
    health_->values["classification_valid"] = "true";
    health_->values["ground_reference_valid"] = "true";
    health_->values["input_points"] = std::to_string(scan.counts.input);
    health_->values["retained_points"] = std::to_string(scan.counts.retained);
    health_->values["obstacle_points"] = std::to_string(classification_.obstacles);
    health_->values["ground_points"] = std::to_string(classification_.ground);
    health_->values["traversable_points"] = std::to_string(classification_.traversable);
    health_->values["unknown_points"] = std::to_string(classification_.unknown);
    health_->values["unconfirmed_points"] = std::to_string(classification_.unconfirmed);
    report(scan, start, tf_ms, filter_ms);
    publish_health();
  }

  void publish_health() {
    const auto now = get_clock()->now();
    health_->clock(now.nanoseconds());
    health_->values["received_total"] = std::to_string(received_);
    health_->values["processed_total"] = std::to_string(processed_);
    health_->values["rejected_total"] = std::to_string(invalid_);
    health_->values["tf_rejected_total"] = std::to_string(tf_rejected_);
    health_->values["stamp_rejected_total"] = std::to_string(stamp_rejected_);
    const auto found = health_->values.find("last_valid_stamp_ns");
    if (found != health_->values.end() && !health_->rewound())
      health_->values["current_valid_scan_age_sec"] = std::to_string(
        (now.nanoseconds()-std::stoll(found->second))*1e-9);
    auto status = health_->status();
    if (!costmap_reason_.empty() && status.level < costmap_level_) {
      status.level = costmap_level_; status.message = "costmap: "+costmap_reason_;
      for (auto &v : status.values) if (v.key == "state")
        v.value = costmap_level_ == status.ERROR ? "UNAVAILABLE" : "DEGRADED";
    }
    health_output_->publish(status, now);
    // Keep transition logging and /diagnostics throttled. Navigation needs
    // the current evidence ages even while the pipeline remains healthy.
    const auto steady = Steady::now();
    if (pipeline_status_->get_subscription_count() && steady - last_status_ >= std::chrono::milliseconds(50)) {
      diagnostic_msgs::msg::DiagnosticArray message;
      message.header.stamp = now;
      message.status.push_back(status);
      pipeline_status_->publish(message);
      last_status_ = steady;
    }
  }

  void report(const rp::Scan &scan, Steady::time_point start, double tf_ms, double filter_ms) {
    const auto report_start = Steady::now();
    if (!stats_pub_) return;
    diagnostic_msgs::msg::DiagnosticArray message;
    message.header = scan.header;  // Acquisition context, never restamped as fresh data.
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "perception/preprocessing_scan";
    status.hardware_id = sensor_frame_;
    status.level = scan.valid ? status.OK : status.WARN;
    status.message = scan.reason;
    auto value = [&](const std::string &key, auto number) {
      diagnostic_msgs::msg::KeyValue pair;
      pair.key = key;
      pair.value = std::to_string(number);
      status.values.push_back(pair);
    };
    value("valid", scan.valid);
    value("input", scan.counts.input);
    value("nonfinite", scan.counts.nonfinite);
    value("below_min", scan.counts.below_min);
    value("above_max", scan.counts.above_max);
    value("self", scan.counts.self);
    value("retained", scan.counts.retained);
    value("received_total", received_);
    value("processed_total", processed_);
    value("invalid_clouds_total", invalid_);
    value("tf_rejected_total", tf_rejected_);
    value("stamp_rejected_total", stamp_rejected_);
    value("sensor_origin_body_x", scan.sensor_origin_body.x());
    value("sensor_origin_body_y", scan.sensor_origin_body.y());
    value("sensor_origin_body_z", scan.sensor_origin_body.z());
    value("ground_valid", scan.ground.valid);
    value("classification_valid", classification_.valid);
    if (classification_.valid) {
      value("ground", classification_.ground);
      value("traversable", classification_.traversable);
      value("unknown", classification_.unknown);
      value("candidates", classification_.candidates);
      value("unique_candidates", classification_.unique_candidates);
      value("unconfirmed", classification_.unconfirmed);
      value("obstacles", classification_.obstacles);
      value("qualified_clearing", 0);
    }
    if (scan.ground.valid) {
      value("ground_offset_m", scan.ground.offset);
      value("ground_normal_x", scan.ground.normal.x());
      value("ground_normal_y", scan.ground.normal.y());
      value("ground_normal_z", scan.ground.normal.z());
      if (!scan.points.empty()) {
        double low = INFINITY, high = -INFINITY;
        for (const auto &point : scan.points) {
          const auto height = scan.ground.signed_height(point.body);
          low = std::min(low, height); high = std::max(high, height);
        }
        value("signed_height_min_m", low);
        value("signed_height_max_m", high);
      }
    }
    value("tf_ms", tf_ms);
    value("filter_ms", filter_ms);
    // Publishing this result can itself block. Expose its measured duration
    // on the next result rather than calling a pre-publish timer a full callback.
    value("previous_result_stamp_ns", previous_result_stamp_ns_);
    value("previous_stats_publish_ms", previous_stats_publish_ms_);
    value("previous_complete_callback_ms", previous_complete_callback_ms_);
    for (const auto &timing : timings_) value(timing.first, timing.second);
    value("report_prepare_ms", std::chrono::duration<double,std::milli>(Steady::now()-report_start).count());
    value("processing_ms", std::chrono::duration<double,std::milli>(Steady::now()-start).count());
    message.status.push_back(status);
    const auto stats_start = Steady::now();
    stats_pub_->publish(message);
    previous_stats_publish_ms_ = std::chrono::duration<double,std::milli>(Steady::now()-stats_start).count();
    previous_complete_callback_ms_ = std::chrono::duration<double,std::milli>(Steady::now()-start).count();
    previous_result_stamp_ns_ = static_cast<std::int64_t>(scan.header.stamp.sec)*1000000000+scan.header.stamp.nanosec;
    if (previous_stats_publish_ms_ > 100)
      RCLCPP_WARN(get_logger(), "Debug stats publication stalled %.3f ms at stamp %ld; full callback %.3f ms",
        previous_stats_publish_ms_, static_cast<long>(previous_result_stamp_ns_), previous_complete_callback_ms_);
  }

  std::string sensor_frame_, body_frame_, costmap_reason_, costmap_observations_, costmap_updates_;
  std::uint8_t costmap_level_ = 0;
  double minimum_, maximum_, padding_, timeout_, max_age_, future_, support_height_;
  std::int64_t last_stamp_ns_ = 0;
  std::uint64_t received_ = 0, processed_ = 0, invalid_ = 0, tf_rejected_ = 0, stamp_rejected_ = 0;
  std::unique_ptr<rp::Health> health_;
  std::unique_ptr<rp::HealthOutput> health_output_;
  rclcpp::TimerBase::SharedPtr health_timer_;
  rclcpp::JumpHandler::SharedPtr clock_jump_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr costmap_health_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pipeline_status_;
  Steady::time_point last_status_;
  std::vector<rp::Volume> volumes_;
  rp::ClassifierConfig classifier_;
  rp::Classification classification_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub_, clearing_pub_;
  std::map<rp::Category,rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> category_pubs_;
  // Optional per-scan debug timing; no policy, TF fallback or health behavior.
  std::map<std::string, double> timings_;
  std::int64_t previous_result_stamp_ns_ = 0;
  double previous_stats_publish_ms_ = 0, previous_complete_callback_ms_ = 0;
  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr stats_pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int code = 0;
  try { rclcpp::spin(std::make_shared<PerceptionNode>()); }
  catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("rover_perception"), "%s", e.what());
    code = 1;
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return code;
}
