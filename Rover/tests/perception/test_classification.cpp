#include "rover_perception/classification.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <cstring>
#include <limits>
#include <random>
#include <set>

namespace rp=rover_perception;
using C=rp::Category;

rp::Scan scan_of(const std::vector<Eigen::Vector3d> &points) {
  rp::Scan scan;
  scan.valid=true; scan.header.frame_id="lidar_link"; scan.header.stamp.sec=1;
  scan.sensor_origin_body={.075,0,.0825};
  scan.ground.valid=true;
  scan.ground.header=scan.header; scan.ground.header.frame_id="base_link";
  scan.ground.acquisition_header=scan.header;
  for (const auto &point:points) scan.points.push_back({point,point,scan.points.size()});
  return scan;
}

TEST(Classification, ExactThresholdBoundariesAndNegativeHeights) {
  rp::ClassifierConfig c;
  const double inf=std::numeric_limits<double>::infinity();
  EXPECT_EQ(rp::height_category(std::nextafter(-c.ground_tolerance_m,-inf),c),C::Unknown);
  EXPECT_EQ(rp::height_category(-c.ground_tolerance_m,c),C::Ground);
  EXPECT_EQ(rp::height_category(0,c),C::Ground);
  EXPECT_EQ(rp::height_category(c.ground_tolerance_m,c),C::Ground);
  EXPECT_EQ(rp::height_category(std::nextafter(c.ground_tolerance_m,inf),c),C::Traversable);
  EXPECT_EQ(rp::height_category(c.traversable_height_m,c),C::Traversable);
  EXPECT_EQ(rp::height_category(std::nextafter(c.traversable_height_m,inf),c),C::Unconfirmed);
  auto result=rp::classify(scan_of({{0,0,-.006},{0,0,-.004},{0,0,.01},{0,0,.02}}),c,"base_link");
  ASSERT_TRUE(result.valid);
  EXPECT_EQ(result.unknown,1u); EXPECT_EQ(result.ground,1u); EXPECT_EQ(result.traversable,1u);
  EXPECT_EQ(result.unconfirmed,1u); EXPECT_EQ(result.obstacles,0u);
}

TEST(Classification, DuplicatesAndGroundDoNotInventSupport) {
  auto scan=scan_of({{0,0,.02},{0,0,.02},{0,0,.02},{0,0,0},{0,0,.01}});
  auto result=rp::classify(scan,{},"base_link");
  ASSERT_TRUE(result.valid);
  EXPECT_EQ(result.candidates,3u); EXPECT_EQ(result.unique_candidates,1u);
  EXPECT_EQ(result.obstacles,0u); EXPECT_EQ(result.unconfirmed,3u);
  for (int i=0;i<3;++i) EXPECT_EQ(result.support[i],1u);
  scan.points.push_back({{.03,0,.02},{.03,0,.02},5});
  result=rp::classify(scan,{},"base_link");
  EXPECT_EQ(result.unique_candidates,2u); EXPECT_EQ(result.obstacles,4u);
  for (int i=0;i<3;++i) EXPECT_EQ(result.support[i],2u);
}

TEST(Classification, RadiusIsInclusiveAndThreeDimensional) {
  rp::ClassifierConfig c; c.support_radius_m=.125;
  auto result=rp::classify(scan_of({{0,0,.03125},{.125,0,.03125}}),c,"base_link");
  EXPECT_EQ(result.obstacles,2u);
  result=rp::classify(scan_of({{0,0,.03125},{std::nextafter(.125,1.),0,.03125}}),c,"base_link");
  EXPECT_EQ(result.obstacles,0u);
  result=rp::classify(scan_of({{0,0,.03125},{0,0,.16}}),c,"base_link");
  EXPECT_EQ(result.obstacles,0u);
}

TEST(Classification, SupportIsLocalAndNotTransitive) {
  rp::ClassifierConfig c; c.minimum_support=3;
  const auto result=rp::classify(scan_of({{0,0,.02},{.03,0,.02},{.06,0,.02}}),c,"base_link");
  EXPECT_EQ(result.support,(std::vector<std::size_t>{2,3,2}));
  EXPECT_EQ(result.labels,(std::vector<C>{C::Unconfirmed,C::Obstacle,C::Unconfirmed}));
}

TEST(Classification, GridMatchesIndependentBruteForceAcrossNegativeCellsAndInputOrder) {
  std::mt19937 random(17);
  std::uniform_real_distribution<double> xy(-.15,.15), z(.016,.08);
  std::vector<Eigen::Vector3d> points;
  for (int i=0;i<200;++i) { points.emplace_back(xy(random),xy(random),z(random)); if(i%7==0) points.push_back(points.back()); }
  for (int i=0;i<20;++i) points.emplace_back(xy(random),xy(random),0);
  for (int order=0;order<2;++order) {
    for (std::size_t minimum : {2u,3u}) {
      rp::ClassifierConfig c; c.minimum_support=minimum;
      const auto scan=scan_of(points);
      const auto result=rp::classify(scan,c,"base_link"); ASSERT_TRUE(result.valid);
      std::set<std::array<double,3>> distinct;
      for (const auto &p:points) if(p.z()>c.traversable_height_m) distinct.insert({p.x(),p.y(),p.z()});
      for (std::size_t i=0;i<points.size();++i) {
        if (points[i].z()<=c.traversable_height_m) { EXPECT_EQ(result.support[i],0u); continue; }
        std::size_t support=0;
        for (const auto &p:distinct)
          if ((points[i]-Eigen::Vector3d(p[0],p[1],p[2])).squaredNorm()<=c.support_radius_m*c.support_radius_m) ++support;
        EXPECT_EQ(result.support[i],support);
        EXPECT_EQ(result.labels[i],support>=minimum ? C::Obstacle : C::Unconfirmed);
      }
    }
    std::reverse(points.begin(),points.end());
  }
}

TEST(Classification, InvalidConfigurationFails) {
  rp::ClassifierConfig c;
  EXPECT_NO_THROW(rp::validate_classifier(c));
  c.ground_tolerance_m=-.001; EXPECT_THROW(rp::validate_classifier(c),std::invalid_argument);
  c={}; c.traversable_height_m=c.ground_tolerance_m; EXPECT_THROW(rp::validate_classifier(c),std::invalid_argument);
  c={}; c.minimum_support=1; EXPECT_THROW(rp::validate_classifier(c),std::invalid_argument);
  for (double radius : {0.,-1.,1e-300,std::numeric_limits<double>::quiet_NaN()}) {
    c={}; c.support_radius_m=radius; EXPECT_THROW(rp::validate_classifier(c),std::invalid_argument);
  }
}

TEST(Classification, InvalidScanPlaneAndAcquisitionNeverProduceValidResults) {
  auto scan=scan_of({{0,0,.02}});
  scan.valid=false; EXPECT_FALSE(rp::classify(scan,{},"base_link").valid);
  scan.valid=true; scan.ground.valid=false; EXPECT_FALSE(rp::classify(scan,{},"base_link").valid);
  scan.ground.valid=true; EXPECT_FALSE(rp::classify(scan,{},"odom").valid);
  scan.ground.header.stamp.sec=2; EXPECT_FALSE(rp::classify(scan,{},"base_link").valid);
  scan=scan_of({{0,0,.02}}); scan.ground.acquisition_header.frame_id="other";
  EXPECT_FALSE(rp::classify(scan,{},"base_link").valid);
  scan=scan_of({{0,0,.02}}); scan.ground.normal.z()=2;
  EXPECT_FALSE(rp::classify(scan,{},"base_link").valid);
  scan=scan_of({{0,0,std::numeric_limits<double>::quiet_NaN()}});
  EXPECT_FALSE(rp::classify(scan,{},"base_link").valid);
}

TEST(Classification, ValidEmptyScanHasNoObstacleOrFreeSpaceClaim) {
  const auto scan=scan_of({}); const auto result=rp::classify(scan,{},"base_link");
  EXPECT_TRUE(result.valid); EXPECT_TRUE(result.labels.empty()); EXPECT_EQ(result.obstacles,0u);
  EXPECT_EQ(result.header,scan.header); EXPECT_EQ(result.sensor_origin_body,scan.sensor_origin_body);
}

TEST(Classification, UsesSuppliedPlaneAndOriginalCloudRecords) {
  auto scan=scan_of({{0,0,0},{.25,0,.02},{.28,0,.02}});
  const auto result=rp::classify(scan,{},"base_link");
  sensor_msgs::msg::PointCloud2 raw;
  raw.header=scan.header; raw.height=1; raw.width=3; raw.point_step=16; raw.row_step=48;
  sensor_msgs::msg::PointField field; field.name="x"; field.offset=0; field.datatype=field.FLOAT32; field.count=1;
  raw.fields.push_back(field); raw.data.resize(48);
  for (std::size_t i=0;i<raw.data.size();++i) raw.data[i]=i;
  auto cloud=rp::classified_cloud(raw,scan,result,C::Obstacle);
  EXPECT_EQ(cloud.header,raw.header); EXPECT_EQ(cloud.fields,raw.fields); EXPECT_EQ(cloud.width,2u);
  EXPECT_EQ(cloud.data,(std::vector<std::uint8_t>(raw.data.begin()+16,raw.data.end())));
  scan.ground.normal=Eigen::Vector3d(0,1,1).normalized();
  const auto tilted=rp::classify(scan,{},"base_link");
  EXPECT_EQ(tilted.traversable,2u);  // C consumes B's plane interface, not body Z directly.
}
