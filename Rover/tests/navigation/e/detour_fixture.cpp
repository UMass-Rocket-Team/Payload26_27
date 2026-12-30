// Test-only access to the installed planner from the disconnected Python rig.
#include <cstring>
#include <pybind11/pybind11.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rover_map_bridge/local_planner.hpp>

namespace py = pybind11;
namespace {
using namespace rover_map_bridge;
using msg::Snapshot;

template<class Message>
Message decode(const py::bytes &input) {
  const std::string data = input;
  rclcpp::SerializedMessage buffer(data.size());
  auto &raw = buffer.get_rcl_serialized_message();
  std::memcpy(raw.buffer, data.data(), data.size());
  raw.buffer_length = data.size();
  Message message;
  rclcpp::Serialization<Message>().deserialize_message(&buffer, &message);
  return message;
}

template<class Message>
py::bytes encode(const Message &message) {
  rclcpp::SerializedMessage buffer;
  rclcpp::Serialization<Message>().serialize_message(&message, &buffer);
  const auto &raw = buffer.get_rcl_serialized_message();
  return py::bytes(reinterpret_cast<const char *>(raw.buffer), raw.buffer_length);
}

class Fixture {
 public:
  Fixture() {
    rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    if (rcl_enable_ros_time_override(clock_->get_clock_handle()) != RCL_RET_OK)
      throw std::runtime_error("Cannot initialize the fixture clock");
    planner_ = std::make_unique<LocalPlanner>(clock_);
  }
  ~Fixture() {
    planner_.reset();
    rclcpp::shutdown();
  }
  void sample(int64_t now, const py::bytes &snapshot, const py::bytes &pose,
              const py::bytes &velocity, bool dwell) {
    if (now < clock_->now().nanoseconds() ||
        rcl_set_ros_time_override(clock_->get_clock_handle(), now) != RCL_RET_OK)
      throw std::runtime_error("Invalid fixture time");
    grid_ = std::make_shared<Snapshot>(decode<Snapshot>(snapshot));
    request_.pose = decode<geometry_msgs::msg::PoseStamped>(pose);
    request_.velocity = decode<geometry_msgs::msg::TwistStamped>(velocity);
    request_.dwell_confirmed = dwell;
  }
  py::dict plan(const std::string &id, const py::bytes &nominal, double progress, double margin) {
    request_.segment_id = id;
    request_.nominal = decode<nav_msgs::msg::Path>(nominal);
    request_.progress_m = progress;
    request_.tracking_margin_m = margin;
    detour_ = planner_->plan(grid_, request_, current_);
    if (detour_.decision != Decision::detour)
      throw std::runtime_error("No detour, decision " + std::to_string(int(detour_.decision)));
    py::list legs;
    for (const auto &leg : detour_.legs) legs.append(encode(leg));
    py::dict result;
    result["legs"] = legs;
    result["rejoin"] = encode(detour_.rejoin);
    result["distance"] = detour_.length_m;
    result["clearance"] = detour_.clearance_m;
    result["side"] = detour_.side;
    result["rejoin_m"] = detour_.rejoin_m;
    result["epoch"] = detour_.epoch;
    result["generation"] = detour_.generation;
    return result;
  }
  bool revalidate(size_t leg) {
    return planner_->revalidate(*grid_, detour_, leg, request_.pose, current_);
  }
  bool rejoined() {
    return planner_->rejoined(*grid_, detour_, request_, current_);
  }
 private:
  rclcpp::Clock::SharedPtr clock_ = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  std::unique_ptr<LocalPlanner> planner_;
  Request request_;
  Detour detour_;
  Snapshot::SharedPtr grid_;
  // The single-threaded caller checks live TF, pipeline health, receipt
  // ages and full mirror equality before providing each immutable sample.
  LocalPlanner::Current current_ = [this](const Snapshot &map) { return grid_.get() == &map; };
};
}  // namespace

PYBIND11_MODULE(detour_fixture, module) {
  py::class_<Fixture>(module, "Planner")
    .def(py::init<>())
    .def("sample", &Fixture::sample)
    .def("plan", &Fixture::plan)
    .def("revalidate", &Fixture::revalidate)
    .def("rejoined", &Fixture::rejoined);
}
