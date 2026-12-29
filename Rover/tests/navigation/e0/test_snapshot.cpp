#include <gtest/gtest.h>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav2_costmap_2d/costmap_topic_collision_checker.hpp>
#include "rover_map_bridge/layers.hpp"

using namespace std::chrono_literals;
using rover_map_bridge::msg::Snapshot;

// Supply known input pairs directly to the same subscribers used by Spin.
class TestFootprint : public nav2_costmap_2d::FootprintSubscriber {
 public:
  using FootprintSubscriber::FootprintSubscriber;
  using FootprintSubscriber::footprint_callback;
};

TEST(SnapshotBridge, StockSpinCheckerAcceptsMixedInputs) {
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("spin_checker_test");
  tf2_ros::Buffer tf(node->get_clock());
  nav2_costmap_2d::CostmapSubscriber grid(node, "/test_grid");
  TestFootprint footprint(node, "/test_footprint", tf, "base_link", 0.);
  nav2_costmap_2d::CostmapTopicCollisionChecker checker(grid, footprint);
  auto raw = std::make_shared<nav2_msgs::msg::Costmap>();
  raw->header.frame_id = "odom";
  raw->header.stamp = node->now();
  raw->metadata.update_time = raw->header.stamp;
  raw->metadata.size_x = raw->metadata.size_y = 600;
  raw->metadata.resolution = .02;
  raw->metadata.origin.position.x = raw->metadata.origin.position.y = -6.;
  raw->metadata.origin.orientation.w = 1.;
  raw->data.resize(360000, 0);
  grid.costmapCallback(raw);
  auto polygon = std::make_shared<geometry_msgs::msg::PolygonStamped>();
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "odom";
  transform.child_frame_id = "base_link";
  transform.transform.rotation.w = 1.;
  ASSERT_TRUE(tf.setTransform(transform, "fixture", true));
  polygon->header.frame_id = "odom";
  polygon->header.stamp = node->now();
  for (float x : {-.1f, .1f, .1f, -.1f}) {
    geometry_msgs::msg::Point32 point;
    point.x = x;
    point.y = polygon->polygon.points.size() < 2 ? -.06f : .06f;
    polygon->polygon.points.push_back(point);
  }
  footprint.footprint_callback(polygon);
  geometry_msgs::msg::Pose2D pose;
  EXPECT_TRUE(checker.isCollisionFree(pose));
  // A different generation's footprint arrives while the old grid is cached.
  auto newer = std::make_shared<geometry_msgs::msg::PolygonStamped>(*polygon);
  newer->header.stamp = node->now();
  for (auto &point : newer->polygon.points) point.x *= 2.;
  footprint.footprint_callback(newer);
  EXPECT_NE(raw->header.stamp, newer->header.stamp);
  EXPECT_TRUE(checker.isCollisionFree(pose));
  // The corresponding occupied grid changes the result when it finally arrives.
  auto blocked = std::make_shared<nav2_msgs::msg::Costmap>(*raw);
  blocked->header.stamp = newer->header.stamp;
  blocked->metadata.update_time = newer->header.stamp;
  std::fill(blocked->data.begin(), blocked->data.end(), 254);
  grid.costmapCallback(blocked);
  EXPECT_FALSE(checker.isCollisionFree(pose));
  rclcpp::shutdown();
}

TEST(SnapshotBridge, FullRawGridAndFailClosed) {
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<nav2_costmap_2d::Costmap2DROS>("local_costmap");
  node->set_parameters({
    {"global_frame", "odom"}, {"robot_base_frame", "base_link"},
    {"width", 12}, {"height", 12}, {"resolution", .02},
    {"rolling_window", false}, {"track_unknown_space", false},
    {"footprint", "[[-0.1,-0.06],[-0.1,0.06],[0.1,0.06],[0.1,-0.06]]"},
    {"footprint_padding", .01}, {"plugins", std::vector<std::string>{"snapshot"}}});
  node->declare_parameter("snapshot.plugin", "rover_map_bridge::SnapshotLayer");
  ASSERT_EQ(node->on_configure(node->get_current_state()), nav2_util::CallbackReturn::SUCCESS);
  auto *map = node->getLayeredCostmap();
  auto layer = std::dynamic_pointer_cast<rover_map_bridge::SnapshotLayer>(map->getPlugins()->at(0));
  ASSERT_TRUE(layer);
  layer->activate();
  auto *grid = map->getCostmap();
  ASSERT_EQ(grid->getSizeInCellsX(), 600u);
  ASSERT_EQ(grid->getSizeInCellsY(), 600u);
  auto pub = node->create_publisher<Snapshot>("/perception/map_snapshot", 1);
  pub->on_activate();
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (!pub->get_subscription_count() && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(5ms);
  ASSERT_EQ(pub->get_subscription_count(), 1u);
  Snapshot sample;
  sample.valid = true;
  sample.epoch = 1;
  sample.width = sample.height = 600;
  sample.resolution = .02;
  sample.pose.header.frame_id = "odom";
  sample.base_frame = "base_link";
  sample.pose.pose.orientation.w = 1.;
  sample.padded_footprint = node->getRobotFootprint();
  sample.cells.resize(360000);
  for (size_t index = 0; index < sample.cells.size(); ++index)
    sample.cells[index] = index % 256;
  auto send = [&](Snapshot message) {
    pub->publish(message);
    std::this_thread::sleep_for(30ms);
    map->updateMap(0., 0., 0.);
  };
  auto next = [&] {
    sample.update_stamp = sample.pose.header.stamp = sample.observation_stamp = node->now();
    ++sample.generation;
    return sample;
  };
  auto blocked = [&] {
    EXPECT_FALSE(map->isCurrent());
    EXPECT_FALSE(layer->applied());
    EXPECT_TRUE(std::all_of(grid->getCharMap(), grid->getCharMap()+360000,
                            [](uint8_t c) { return c == 254; }));
  };
  map->updateMap(0., 0., 0.);
  blocked();
  for (double origin : {-6., -5.98, -4.123, -9.02}) {
    sample.origin_x = origin;
    sample.origin_y = -6.;
    send(next());
    ASSERT_TRUE(map->isCurrent());
    ASSERT_TRUE(layer->applied());
    EXPECT_EQ(*layer->applied(), sample);
    EXPECT_EQ(grid->getOriginX(), sample.origin_x);
    EXPECT_EQ(grid->getOriginY(), sample.origin_y);
    EXPECT_EQ(grid->getResolution(), sample.resolution);
    EXPECT_TRUE(std::equal(sample.cells.begin(), sample.cells.end(), grid->getCharMap()));
  }
  send(sample);
  blocked();
  auto bad = next();
  bad.cells.pop_back();
  send(bad);
  blocked();
  bad = next();
  bad.padded_footprint[0].x += .01;
  send(bad);
  blocked();
  bad = next();
  bad.observation_stamp = rclcpp::Time(1, 0);
  send(bad);
  blocked();
  bad = next();
  bad.pose.header.frame_id = "map";
  send(bad);
  blocked();
  bad = next();
  bad.origin_x = NAN;
  send(bad);
  blocked();
  bad = next();
  bad.pose.pose.orientation.w = 0.;
  send(bad);
  blocked();
  bad = next();
  bad.update_stamp = node->now() + rclcpp::Duration::from_seconds(1.);
  send(bad);
  blocked();
  bad = next();
  bad.resolution = .04;
  send(bad);
  blocked();
  bad = next();
  bad.valid = false;
  send(bad);
  blocked();
  send(next());
  ASSERT_TRUE(map->isCurrent());
  std::this_thread::sleep_for(310ms);
  map->updateMap(0., 0., 0.);
  blocked();
  send(next());
  ASSERT_TRUE(map->isCurrent());
  layer->deactivate();
  map->updateMap(0., 0., 0.);
  blocked();
  layer->activate();
  send(sample);
  blocked();
  ++sample.epoch;
  sample.generation = 0;
  send(next());
  ASSERT_TRUE(map->isCurrent());
  layer->deactivate();
  layer.reset();
  node->on_cleanup(node->get_current_state());
  node.reset();
  rclcpp::shutdown();
}
