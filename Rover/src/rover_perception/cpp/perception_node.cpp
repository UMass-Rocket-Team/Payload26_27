#include "rover_perception/cloud_preprocessing.hpp"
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
    ++received_;
    rp::Scan scan;
    scan.header = cloud.header;
    double tf_ms = 0, filter_ms = 0;
    auto reject = [&](const std::string &reason) {
      scan.valid = false;
      scan.reason = reason;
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
      transforms.emplace(sensor_frame_, transform(sensor_frame_, stamp, deadline));
      std::vector<rp::ResolvedVolume> resolved;
      resolved.reserve(volumes_.size());
      for (const auto &v : volumes_) {
        if (!transforms.count(v.frame)) transforms.emplace(v.frame, transform(v.frame, stamp, deadline));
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
    const auto finished = get_clock()->now();
    if (finished < now || (finished-stamp).seconds() < -future_) {
      reject("clock_changed_after_processing"); return;
    }
    if ((finished-stamp).seconds() > max_age_) { reject("stale_after_processing"); return; }
    scan.ground = rp::fixed_ground_reference(support_height_, body_frame_, scan.header);
    if (cloud_pub_) cloud_pub_->publish(rp::filtered_cloud(cloud, scan));
    report(scan, start, tf_ms, filter_ms);
  }

  void report(const rp::Scan &scan, Steady::time_point start, double tf_ms, double filter_ms) {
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
    value("processing_ms", std::chrono::duration<double,std::milli>(Steady::now()-start).count());
    message.status.push_back(status);
    stats_pub_->publish(message);
  }

  std::string sensor_frame_, body_frame_, last_reason_;
  double minimum_, maximum_, padding_, timeout_, max_age_, future_, support_height_;
  std::int64_t last_stamp_ns_ = 0, last_now_ns_ = 0;
  std::uint64_t received_ = 0, processed_ = 0, invalid_ = 0, tf_rejected_ = 0, stamp_rejected_ = 0;
  Steady::time_point last_warning_{};
  std::vector<rp::Volume> volumes_;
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
