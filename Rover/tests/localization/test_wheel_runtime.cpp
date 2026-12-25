#include <gtest/gtest.h>
#include "rover_wheel_runtime.hpp"
#include <rcl/time.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <chrono>
#include <atomic>
#include <thread>
#include <cstdlib>
#include <fstream>

namespace {
constexpr int64_t sim=2000000000LL;
struct Harness {
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<rover_wheel::Runtime> runtime;
  std::string directory;
  explicit Harness(bool enabled=false) {
    if(!rclcpp::ok())rclcpp::init(0,nullptr);
    const char *base=std::getenv("WHEEL_RUNTIME_TEST_ROOT");
    std::string pattern=std::string(base?base:"/tmp")+"/wheel-runtime-XXXXXX";
    std::vector<char> path(pattern.begin(),pattern.end());path.push_back(0);
    const char *created=mkdtemp(path.data());if(!created)throw std::runtime_error("mkdtemp");directory=created;
    rclcpp::NodeOptions options;
    options.use_clock_thread(false).parameter_overrides({
      rclcpp::Parameter("use_sim_time",true),
      rclcpp::Parameter("rover_wheel_aid.enabled",enabled),
      rclcpp::Parameter("rover_wheel_aid.qualified_imu_profile",true),
      rclcpp::Parameter("rover_wheel_aid.log_directory",directory),
      rclcpp::Parameter("rover_wheel_aid.left_joints",std::vector<std::string>{"left"}),
      rclcpp::Parameter("rover_wheel_aid.right_joints",std::vector<std::string>{"right"}),
      rclcpp::Parameter("rover_wheel_aid.wheel_radius",.0275),
      rclcpp::Parameter("rover_wheel_aid.wheel_separation",.109),
      rclcpp::Parameter("rover_wheel_aid.imu_to_base_rotation",std::vector<double>{1,0,0,0,1,0,0,0,1}),
      rclcpp::Parameter("rover_wheel_aid.imu_to_base_translation",std::vector<double>{0,0,0}),
      rclcpp::Parameter("rover_wheel_aid.instantaneous_lidar",true)});
    node=std::make_shared<rclcpp::Node>("wheel_runtime_unit",options);
    node->declare_parameter("use_imu_as_input",true);
    node->declare_parameter("common.time_lag_imu_to_lidar",0.);
    node->declare_parameter("mapping.imu_time_inte",.001);
    node->declare_parameter("mapping.extrinsic_est_en",false);
    node->declare_parameter("mapping.extrinsic_R",std::vector<double>{1,0,0,0,1,0,0,0,1});
    node->declare_parameter("mapping.extrinsic_T",std::vector<double>{0,0,0});
    runtime.reset(new rover_wheel::Runtime(node));clock(0);
  }
  void clock(int64_t t) {
    auto handle=node->get_clock()->get_clock_handle();
    ASSERT_EQ(rcl_enable_ros_time_override(handle),RCL_RET_OK);
    ASSERT_EQ(rcl_set_ros_time_override(handle,t),RCL_RET_OK);
  }
  void imu(int64_t t) {
    auto m=std::make_shared<sensor_msgs::msg::Imu>();
    m->header.stamp=rclcpp::Time(t);m->linear_acceleration.z=9.8;
    runtime->receive(m);
  }
  void scan(int64_t t,bool valid=true) {
    auto m=std::make_shared<sensor_msgs::msg::PointCloud2>();
    m->header.stamp=rclcpp::Time(t);m->header.frame_id=valid?"lidar_link":"wrong_frame";
    sensor_msgs::PointCloud2Modifier modifier(*m);modifier.setPointCloud2FieldsByString(1,"xyz");modifier.resize(100);
    runtime->receive_scan(m);
  }
  void admit() {clock(sim);scan(sim);imu(sim);ASSERT_TRUE(runtime->healthy());}
};
}
TEST(WheelRuntime, StartupSamplesAreNotAdmittedOrBufferedWithoutClock) {
  Harness h;for(int i=0;i<500;++i)h.imu(sim+i*1000000);
  EXPECT_FALSE(h.runtime->healthy());EXPECT_TRUE(h.runtime->drain().empty());
  h.admit();auto messages=h.runtime->drain();ASSERT_EQ(messages.size(),1u);
  EXPECT_EQ(rclcpp::Time(messages[0]->header.stamp).nanoseconds(),sim);
}
TEST(WheelRuntime, MissingOrMalformedLidarCannotAdmit) {
  Harness h;h.clock(sim);h.scan(sim,false);
  for(int i=0;i<400;++i)h.imu(sim);
  EXPECT_FALSE(h.runtime->healthy());EXPECT_TRUE(h.runtime->drain().empty());
  h.admit();EXPECT_EQ(h.runtime->drain().size(),1u);
}
TEST(WheelRuntime, AdmittedIntakeStillFailsAtOriginalCapacity) {
  Harness h;h.admit();
  for(int i=1;i<=256;++i){h.clock(sim+i*1000000);h.imu(sim+i*1000000);}
  EXPECT_FALSE(h.runtime->healthy());EXPECT_TRUE(h.runtime->drain().empty());
}
TEST(WheelRuntime, GapAndClockRewindRemainLatched) {
  for(bool rewind:{false,true}) {
    Harness h;h.admit();ASSERT_EQ(h.runtime->drain().size(),1u);
    h.clock(rewind?sim-1:sim+2000000);
    if(!rewind)h.imu(sim+2000000);
    EXPECT_TRUE(h.runtime->drain().empty());EXPECT_FALSE(h.runtime->healthy());
    h.clock(sim+3000000);h.imu(sim+3000000);EXPECT_FALSE(h.runtime->healthy());
  }
}
TEST(WheelRuntime, FutureImuWaitsWithoutEnteringFilterAndStillExpires) {
  Harness h;h.admit();ASSERT_EQ(h.runtime->drain().size(),1u);
  h.imu(sim+1000000);EXPECT_TRUE(h.runtime->drain().empty());EXPECT_TRUE(h.runtime->healthy());
  std::this_thread::sleep_for(std::chrono::milliseconds(160));
  EXPECT_TRUE(h.runtime->drain().empty());EXPECT_FALSE(h.runtime->healthy());
}
TEST(WheelRuntime, StaleScanAndFilterBuffersKeepOriginalLimits) {
  {Harness h;h.admit();h.runtime->buffer_size(257);EXPECT_FALSE(h.runtime->healthy());}
  {Harness h;h.admit();h.runtime->lidar_buffer_size(9);EXPECT_FALSE(h.runtime->healthy());}
  {Harness h;h.admit();h.runtime->drain();h.scan(sim);h.clock(sim+151000000);
   EXPECT_TRUE(h.runtime->drain_scans().empty());EXPECT_FALSE(h.runtime->healthy());}
}
TEST(WheelRuntime, FutureWheelIsHeldForMatchingClockBeforeScanBoundary) {
  Harness h(true);
  auto pub=h.node->create_publisher<sensor_msgs::msg::JointState>("/joint_states",rclcpp::SensorDataQoS());
  rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(h.node);
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
  while(!pub->get_subscription_count()&&std::chrono::steady_clock::now()<deadline)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  ASSERT_EQ(pub->get_subscription_count(),1u);
  h.admit();h.runtime->drain();h.clock(sim+1000000);h.imu(sim+1000000);h.runtime->drain();h.scan(sim+1000000);
  EXPECT_TRUE(h.runtime->drain_scans().empty());
  sensor_msgs::msg::JointState wheel;wheel.name={"left","right"};wheel.velocity={0,0};wheel.header.stamp=rclcpp::Time(sim+2000000);
  pub->publish(wheel);
  for(int i=0;i<10;++i){executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(1));}
  h.runtime->drain(); // The wheel stamp is still future: no Evidence::add yet.
  h.clock(sim+2000000);h.imu(sim+2000000);h.runtime->drain();
  EXPECT_EQ(h.runtime->drain_scans().size(),1u);EXPECT_TRUE(h.runtime->healthy());
  h.runtime.reset();std::ifstream input(h.directory+"/wheel-aid.csv");
  const std::string log((std::istreambuf_iterator<char>(input)),std::istreambuf_iterator<char>());
  EXPECT_EQ(log.find("wheel age/future"),std::string::npos);
}
TEST(WheelRuntime, MissingWheelsReleaseAfterAlignmentBoundWithoutInventingRest) {
  Harness h(true);h.admit();h.runtime->drain();h.scan(sim);
  EXPECT_TRUE(h.runtime->drain_scans().empty());
  std::this_thread::sleep_for(std::chrono::milliseconds(25));
  h.clock(sim+21000000);
  EXPECT_EQ(h.runtime->drain_scans().size(),1u);EXPECT_TRUE(h.runtime->healthy());
  EXPECT_EQ(h.runtime->observation(2.).kind,rover_wheel::Observation::Unavailable);
}
TEST(WheelRuntime, PersistentExecutorDeliversEveryQualifiedRosImu) {
  Harness h;
  auto sub=h.node->create_subscription<sensor_msgs::msg::Imu>("/wheel_runtime_test_imu",h.runtime->imu_qos(),
    [&h](sensor_msgs::msg::Imu::SharedPtr m){h.runtime->receive(m);},h.runtime->imu_options());
  auto pub=h.node->create_publisher<sensor_msgs::msg::Imu>("/wheel_runtime_test_imu",rclcpp::SensorDataQoS());
  rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(h.node);
  const auto discovered=std::chrono::steady_clock::now()+std::chrono::seconds(2);
  while(!pub->get_subscription_count()&&std::chrono::steady_clock::now()<discovered)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  ASSERT_EQ(pub->get_subscription_count(),1u);h.admit();h.runtime->drain();
  std::atomic<bool> done{false};
  std::thread producer([&](){
    auto next=std::chrono::steady_clock::now();
    for(int i=1;i<=600;++i) {
      next=std::max(next+std::chrono::milliseconds(1),std::chrono::steady_clock::now());
      std::this_thread::sleep_until(next);h.clock(sim+i*1000000);
      sensor_msgs::msg::Imu m;m.header.stamp=rclcpp::Time(sim+i*1000000);m.linear_acceleration.z=9.8;pub->publish(m);
    }
    done=true;
  });
  size_t count=0;const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(3);
  while(std::chrono::steady_clock::now()<deadline&&(!done||count<600)) {
    executor.spin_some();count+=h.runtime->drain().size();
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  }
  producer.join();EXPECT_EQ(count,600u);EXPECT_TRUE(h.runtime->healthy());
}
