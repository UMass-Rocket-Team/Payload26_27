#include "rover_perception/cloud_preprocessing.hpp"
#include "rover_perception/classification.hpp"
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
  PerceptionNode() : Node("rover_perception") {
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
    RCLCPP_INFO(get_logger(), "LiDAR preprocessing ready; %zu volumes, range %.3f-%.3f m, nominal ground z=%.6f m",
                volumes_.size(), minimum_, maximum_, -support_height_);
  }

 private:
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
    rp::Scan scan;
    scan.header = cloud.header;
    double tf_ms = 0, filter_ms = 0;
    auto reject = [&](const std::string &reason) {
      scan.valid = false;
      scan.reason = reason;
      scan.ground.valid = false;
      classification_ = rp::Classification();
      ++invalid_;
      report(scan, start, tf_ms, filter_ms);
    };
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
    if (now.nanoseconds() < last_now_ns_) last_stamp_ns_ = 0;
    last_now_ns_ = now.nanoseconds();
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
    report(scan, start, tf_ms, filter_ms);
  }

  void report(const rp::Scan &scan, Steady::time_point start, double tf_ms, double filter_ms) {
    const auto report_start = Steady::now();
    if (!scan.valid && (scan.reason != last_reason_ || Steady::now()-last_warning_ > std::chrono::seconds(5))) {
      RCLCPP_WARN(get_logger(), "Scan rejected: %s", scan.reason.c_str());
      last_warning_ = Steady::now();
      last_reason_ = scan.reason;
    }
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

  std::string sensor_frame_, body_frame_, last_reason_;
  double minimum_, maximum_, padding_, timeout_, max_age_, future_, support_height_;
  std::int64_t last_stamp_ns_ = 0, last_now_ns_ = 0;
  std::uint64_t received_ = 0, processed_ = 0, invalid_ = 0, tf_rejected_ = 0, stamp_rejected_ = 0;
  Steady::time_point last_warning_{};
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
