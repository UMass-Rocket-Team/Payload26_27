#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <chrono>
#include <thread>
#include <vector>

int main(int argc, char ** argv) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("lidar_publish_probe_smoke");
  std::vector<sensor_msgs::msg::PointCloud2> expected;
  for(int i=0;i<6;++i) {
    sensor_msgs::msg::PointCloud2 m;
    m.header.stamp.sec=2;m.header.stamp.nanosec=100+i*91000000;
    m.header.frame_id="probe_lidar";
    m.height=2;m.width=3;m.is_bigendian=false;m.is_dense=i%2;
    m.point_step=16;m.row_step=48;
    for(int j=0;j<4;++j) {
      sensor_msgs::msg::PointField f;
      f.name=std::vector<std::string>{"x","y","z","intensity"}[j];
      f.offset=j*4;f.datatype=sensor_msgs::msg::PointField::FLOAT32;f.count=1;
      m.fields.push_back(f);
    }
    for(int j=0;j<96;++j)m.data.push_back(static_cast<uint8_t>(i+j));
    expected.push_back(m);
  }
  size_t received=0;bool equal=true;
  auto sub=node->create_subscription<sensor_msgs::msg::PointCloud2>("/lidar/points",10,
    [&](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
      if(received>=expected.size() || !(*m==expected[received]))equal=false;
      ++received;
    });
  auto pub=node->create_publisher<sensor_msgs::msg::PointCloud2>("/lidar/points",10);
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
