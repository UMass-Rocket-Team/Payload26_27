#include "rover_map_bridge/local_planner.hpp"
#include "rover_map_bridge/layers.hpp"
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <thread>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace rover_map_bridge {
using msg::Snapshot;
using geometry_msgs::msg::PoseStamped;
using Steady = std::chrono::steady_clock;
namespace {
PoseStamped pose(double x, double y, double yaw) {
  PoseStamped result;
  result.header.frame_id = "odom";
  result.header.stamp.sec = 10;
  result.pose.position.x = x;
  result.pose.position.y = y;
  result.pose.orientation.z = std::sin(yaw/2.);
  result.pose.orientation.w = std::cos(yaw/2.);
  return result;
}

class DetourTest : public testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0,nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  std::shared_ptr<rclcpp::Clock> clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  std::unique_ptr<LocalPlanner> planner;
  Snapshot::SharedPtr grid = std::make_shared<Snapshot>();
  Request request;
  LocalPlanner::Current current = [this](const Snapshot &s) { return s == *grid; };
  void SetUp() override {
    ASSERT_EQ(rcl_enable_ros_time_override(clock->get_clock_handle()), RCL_RET_OK);
    ASSERT_EQ(rcl_set_ros_time_override(clock->get_clock_handle(),10000000000LL), RCL_RET_OK);
    planner = std::make_unique<LocalPlanner>(clock);
    grid->valid = true;
    grid->epoch = grid->generation = 1;
    grid->width = grid->height = 600;
    grid->resolution = .02;
    grid->origin_x = grid->origin_y = -6.;
    grid->base_frame = "base_link";
    grid->cells.assign(360000,0);
    grid->update_stamp.sec = grid->observation_stamp.sec = 10;
    for (double x : {-.1225,.1225,.1225,-.1225}) {
      geometry_msgs::msg::Point p;
      p.x = x;
      p.y = grid->padded_footprint.size() < 2 ? -.0751 : .0751;
      grid->padded_footprint.push_back(p);
    }
    segment(0.,0.,0.,2.4);
    request.dwell_confirmed = true;
    request.velocity.header.frame_id = "base_link";
    request.velocity.header.stamp.sec = 10;
  }
  void segment(double x, double y, double yaw, double length) {
    request.segment_id = "lane-1";
    request.nominal.header.frame_id = "odom";
    request.nominal.poses.clear();
    for (int i=0; i<=16; ++i)
      request.nominal.poses.push_back(pose(x+length*i/16*std::cos(yaw),y+length*i/16*std::sin(yaw),yaw));
    request.pose = request.nominal.poses.front();
    grid->pose = request.pose;
  }
  void cell(double x, double y, uint8_t cost=254) {
    const int col = std::floor((x-grid->origin_x)/grid->resolution);
    const int row = std::floor((y-grid->origin_y)/grid->resolution);
    grid->cells.at(row*grid->width+col) = cost;
  }
  void wall(double x, double low, double high, uint8_t cost=254) {
    for (double y=low; y<=high; y+=.02) cell(x,y,cost);
  }
  Detour run() {
    const auto start = Steady::now();
    const auto before = *grid;
    const auto nominal = request.nominal;
    auto result = planner->plan(grid,request,current);
    const auto elapsed = std::chrono::duration<double,std::milli>(Steady::now()-start).count();
    EXPECT_LT(elapsed,2000.);
    EXPECT_EQ(before,*grid);
    EXPECT_EQ(nominal,request.nominal);
    std::cout << "plan_ms=" << elapsed << " side=" << result.side << " legs=" << result.legs.size()
              << " length=" << result.length_m << " skip=" << result.rejoin_m-result.start_m
              << " lateral=" << result.lateral_m << " clearance=" << result.clearance_m << '\n';
    return result;
  }
};

TEST_F(DetourTest, FreeAndStopBeforePlanning) {
  EXPECT_EQ(run().decision,Decision::clear);
  cell(.38,.01);
  request.dwell_confirmed = false;
  EXPECT_EQ(run().decision,Decision::stop);
  request.dwell_confirmed = true;
  request.velocity.twist.linear.x = .02;
  EXPECT_EQ(run().decision,Decision::stop);
  request.velocity.twist.linear.x = 0.;
  request.velocity.twist.angular.z = .04;
  EXPECT_EQ(run().decision,Decision::stop);
}

TEST_F(DetourTest, CenterAndExactRejoin) {
  cell(.38,.01);
  const auto plan = run();
  ASSERT_EQ(plan.decision,Decision::detour);
  EXPECT_EQ(plan.segment_id,request.segment_id);
  EXPECT_EQ(plan.rejoin_m,.75);
  EXPECT_GT(plan.length_m,plan.rejoin_m);
  EXPECT_GT(plan.clearance_m,0.);
  EXPECT_GE(plan.clearance_m,.01);
  EXPECT_GT(plan.legs.size(),1u);
  EXPECT_EQ(plan.legs.front().poses.front().pose.position,request.pose.pose.position);
  EXPECT_EQ(plan.legs.back().poses.back().pose.position,plan.rejoin.pose.position);
  EXPECT_DOUBLE_EQ(plan.rejoin.pose.position.x,.75);
  EXPECT_DOUBLE_EQ(plan.rejoin.pose.position.y,0.);
  EXPECT_EQ(plan.rejoin.pose.orientation,request.pose.pose.orientation);
  for (const auto &leg : plan.legs) {
    EXPECT_EQ(leg.header.frame_id,"odom");
    const auto &a = leg.poses.front().pose.position;
    const auto &b = leg.poses.back().pose.position;
    EXPECT_NEAR(tf2::getYaw(leg.poses.front().pose.orientation),std::atan2(b.y-a.y,b.x-a.x),1e-8);
    for (const auto &sample : leg.poses) {
      const auto &p = sample.pose.position;
      EXPECT_GT(std::hypot(p.x-.39,p.y-.01),.143);
    }
  }
  request.pose = plan.rejoin;
  EXPECT_TRUE(planner->rejoined(*grid,plan,request,current));
  cell(1.05,0.);
  EXPECT_FALSE(planner->rejoined(*grid,plan,request,current));
  cell(1.05,0.,0);
  request.pose.pose.position.x += .06;
  EXPECT_FALSE(planner->rejoined(*grid,plan,request,current));
  request.pose = pose(.75,0.,.1);
  EXPECT_FALSE(planner->rejoined(*grid,plan,request,current));
  request.pose = plan.rejoin;
  request.dwell_confirmed = false;
  EXPECT_FALSE(planner->rejoined(*grid,plan,request,current));
}

TEST_F(DetourTest, LeftRightAndGradedCost) {
  wall(.38,-.06,.95);
  auto right = run();
  ASSERT_EQ(right.decision,Decision::detour);
  EXPECT_EQ(right.side,-1);
  std::fill(grid->cells.begin(),grid->cells.end(),0);
  wall(.38,-.95,.06);
  auto left = run();
  ASSERT_EQ(left.decision,Decision::detour);
  EXPECT_EQ(left.side,1);
  std::fill(grid->cells.begin(),grid->cells.end(),0);
  cell(.38,0.);
  for (double x=.18; x<.58; x+=.02) wall(x,.08,.65,240);
  auto graded = run();
  ASSERT_EQ(graded.decision,Decision::detour);
  EXPECT_EQ(graded.side,-1);
}

TEST_F(DetourTest, WallNarrowGapAndBlockedPivot) {
  wall(.38,-1.2,1.2);
  EXPECT_EQ(run().decision,Decision::blocked);
  std::fill(grid->cells.begin(),grid->cells.end(),0);
  wall(.38,-1.2,.18);
  wall(.38,.40,1.2);
  EXPECT_EQ(run().decision,Decision::blocked);
  std::fill(grid->cells.begin(),grid->cells.end(),0);
  cell(.10,.04);
  EXPECT_EQ(run().decision,Decision::blocked);
}

TEST_F(DetourTest, BlockedEndpointAndConnector) {
  segment(0.,0.,0.,.4);
  cell(.4,0.);
  EXPECT_EQ(run().decision,Decision::blocked);
  std::fill(grid->cells.begin(),grid->cells.end(),0);
  segment(0.,0.,M_PI/2,.8);
  request.segment_id = "connector-1";
  cell(.01,.38);
  const auto result = run();
  ASSERT_EQ(result.decision,Decision::detour);
  EXPECT_EQ(result.segment_id,"connector-1");
  EXPECT_NEAR(result.rejoin.pose.position.x,0.,1e-9);
  EXPECT_LE(result.rejoin.pose.position.y,.8);
}

TEST_F(DetourTest, ReturnLaneAndRollingOrigin) {
  segment(2.4,.8,M_PI,2.4);
  request.segment_id = "lane-2";
  request.progress_m = .5;
  request.pose = pose(1.9,.8,M_PI);
  grid->pose = request.pose;
  grid->origin_x = -3.24;
  grid->origin_y = -4.66;
  cell(1.52,.8);
  const auto result = run();
  ASSERT_EQ(result.decision,Decision::detour);
  EXPECT_EQ(result.start_m,.5);
  EXPECT_NEAR(result.rejoin.pose.position.y,.8,1e-8);
  EXPECT_LT(result.rejoin.pose.position.x,1.9);
  EXPECT_EQ(result.segment_id,"lane-2");
}

TEST_F(DetourTest, RevalidateWithoutSwitchingAndInvalidateOnNewObstacle) {
  cell(.38,0.);
  const auto plan = run();
  ASSERT_EQ(plan.decision,Decision::detour);
  ++grid->generation;
  EXPECT_TRUE(planner->revalidate(*grid,plan,0,request.pose,current));
  EXPECT_FALSE(planner->revalidate(*grid,plan,1,request.pose,current));
  EXPECT_TRUE(planner->revalidate(*grid,plan,1,plan.legs[1].poses.front(),current));
  cell(1.10,0.);
  EXPECT_FALSE(planner->revalidate(*grid,plan,0,request.pose,current));
  cell(1.10,0.,0);
  grid->origin_x = -5.8;
  std::fill(grid->cells.begin(),grid->cells.end(),0);
  cell(.38,0.);
  EXPECT_TRUE(planner->revalidate(*grid,plan,0,request.pose,current));
  const auto &corner = plan.legs.front().poses.back().pose.position;
  cell(corner.x,corner.y);
  EXPECT_FALSE(planner->revalidate(*grid,plan,0,request.pose,current));
  ++grid->epoch;
  EXPECT_FALSE(planner->revalidate(*grid,plan,0,request.pose,current));
}

TEST_F(DetourTest, ClusterBeyondFirstRejoinAndBoundedSearch) {
  cell(.38,.01);
  cell(.82,.01);
  cell(.90,.01);
  const auto plan = run();
  ASSERT_EQ(plan.decision,Decision::detour);
  EXPECT_EQ(plan.rejoin_m,1.25);
  EXPECT_LE(plan.lateral_m,1.);
  EXPECT_GT(plan.clearance_m,0.);
  for (double x=.38; x<=2.1; x+=.02) cell(x,.01);
  EXPECT_EQ(run().decision,Decision::blocked);
}

TEST_F(DetourTest, SameSideUntilInvalid) {
  cell(.38,0.);
  const auto first = run();
  ASSERT_EQ(first.decision,Decision::detour);
  for (int i=0; i<4; ++i) {
    ++grid->generation;
    cell(.38,-first.side*.7);
    EXPECT_TRUE(planner->revalidate(*grid,first,0,request.pose,current));
  }
  wall(.38,first.side>0 ? .01 : -.95,first.side>0 ? .95 : .01);
  EXPECT_FALSE(planner->revalidate(*grid,first,0,request.pose,current));
  const auto replacement = run();
  ASSERT_EQ(replacement.decision,Decision::detour);
  EXPECT_EQ(replacement.side,-first.side);
}

TEST_F(DetourTest, E0LayerProvidesTheExactPlanningGeneration) {
  auto node = std::make_shared<nav2_costmap_2d::Costmap2DROS>("e0_planner_input");
  node->set_parameters({{"global_frame","odom"}, {"robot_base_frame","base_link"},
    {"width",12}, {"height",12}, {"resolution",.02}, {"rolling_window",false},
    {"track_unknown_space",false}, {"footprint","[[-0.1,-0.06],[-0.1,0.06],[0.1,0.06],[0.1,-0.06]]"},
    {"footprint_padding",.01}, {"plugins",std::vector<std::string>{"snapshot"}}});
  node->declare_parameter("snapshot.plugin","rover_map_bridge::SnapshotLayer");
  ASSERT_EQ(node->on_configure(node->get_current_state()),nav2_util::CallbackReturn::SUCCESS);
  auto *map = node->getLayeredCostmap();
  auto layer = std::dynamic_pointer_cast<SnapshotLayer>(map->getPlugins()->at(0));
  ASSERT_TRUE(layer);
  layer->activate();
  auto pub = node->create_publisher<Snapshot>("/perception/map_snapshot",1);
  pub->on_activate();
  const auto deadline = Steady::now()+std::chrono::seconds(3);
  while (!pub->get_subscription_count() && Steady::now()<deadline)
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  ASSERT_EQ(pub->get_subscription_count(),1u);
  grid->padded_footprint = node->getRobotFootprint();
  cell(.38,0.);
  grid->pose.header.stamp = grid->observation_stamp = grid->update_stamp = node->now();
  request.pose = grid->pose;
  request.velocity.header.stamp = grid->update_stamp;
  ASSERT_EQ(rcl_set_ros_time_override(clock->get_clock_handle(),node->now().nanoseconds()),RCL_RET_OK);
  pub->publish(*grid);
  while (!layer->applied() && Steady::now()<deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    map->updateMap(0.,0.,0.);
  }
  const auto snapshot = layer->applied();
  ASSERT_TRUE(snapshot);
  ASSERT_EQ(*snapshot,*grid);
  current = [&layer](const Snapshot &candidate) {
    auto applied = layer->applied();
    return applied && applied.get() == &candidate;
  };
  const auto plan = planner->plan(snapshot,request,current);
  EXPECT_EQ(plan.decision,Decision::detour);
  EXPECT_EQ(plan.epoch,snapshot->epoch);
  EXPECT_EQ(plan.generation,snapshot->generation);
  EXPECT_TRUE(std::equal(snapshot->cells.begin(),snapshot->cells.end(),map->getCostmap()->getCharMap()));
  layer->deactivate();
  EXPECT_FALSE(planner->revalidate(*snapshot,plan,0,request.pose,current));
  layer.reset();
  node->on_cleanup(node->get_current_state());
}

TEST_F(DetourTest, UnknownAndExpiredInputs) {
  cell(.38,0.,255);
  EXPECT_EQ(run().decision,Decision::detour);
  grid->observation_stamp.sec = 9;
  EXPECT_EQ(run().decision,Decision::invalid);
  grid->observation_stamp.sec = 10;
  grid->cells.pop_back();
  EXPECT_EQ(run().decision,Decision::invalid);
  grid->cells.push_back(0);
  int calls = 0;
  current = [&](const Snapshot &) { return ++calls < 5; };
  EXPECT_EQ(run().decision,Decision::expired);
}
}  // namespace
}  // namespace rover_map_bridge
