#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <chrono>
#include <thread>
#include <vector>

int main(int argc, char ** argv) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("imu_publish_probe_smoke");
  std::vector<sensor_msgs::msg::Imu> expected;
  for(int i=0;i<6;++i) {
    sensor_msgs::msg::Imu m;
    m.header.stamp.sec=1;m.header.stamp.nanosec=100+i*1000000;
    m.header.frame_id="probe_imu";m.orientation.w=1;
    m.linear_acceleration.x=7+i;m.linear_acceleration.y=8;m.linear_acceleration.z=9;
    m.angular_velocity.x=1;m.angular_velocity.y=2;m.angular_velocity.z=3;
    for(int j=0;j<9;++j) {
      m.orientation_covariance[j]=i+j+.125;
      m.angular_velocity_covariance[j]=i+j+.25;
      m.linear_acceleration_covariance[j]=i+j+.5;
    }
    expected.push_back(m);
  }
  size_t received=0;bool equal=true;
  auto sub=node->create_subscription<sensor_msgs::msg::Imu>("/imu/data",10,
    [&](sensor_msgs::msg::Imu::ConstSharedPtr m) {
      if(received>=expected.size() || !(*m==expected[received]))equal=false;
      ++received;
    });
  auto pub=node->create_publisher<sensor_msgs::msg::Imu>("/imu/data",10);
  rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(node);
  auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(3);
  while(!pub->get_subscription_count()&&std::chrono::steady_clock::now()<deadline) {
    executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  for(const auto & m:expected)pub->publish(m);
  while(received<expected.size()&&std::chrono::steady_clock::now()<deadline) {
    executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  rclcpp::shutdown();
  return equal&&received==expected.size()?0:1;
}
