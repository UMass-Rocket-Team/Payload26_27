#include "rover_perception/cloud_preprocessing.hpp"
#include <gtest/gtest.h>
#include <cstring>
#include <limits>

namespace rp = rover_perception;
using Cloud = sensor_msgs::msg::PointCloud2;

static Cloud cloud(const std::vector<Eigen::Vector3f> &points, bool big = false, unsigned height = 1) {
  Cloud c;
  c.header.frame_id = "lidar_link";
  c.header.stamp.sec = 42;
  c.header.stamp.nanosec = 123;
  c.height = height;
  c.width = points.size()/height;
  c.point_step = 20;
  c.row_step = c.width*c.point_step+4;  // Deliberate row padding.
  c.is_bigendian = big;
  for (unsigned i = 0; i < 3; ++i) {
    sensor_msgs::msg::PointField f;
    f.name = std::array<std::string,3>{"z","x","y"}[i];
    f.offset = i*4; f.count = 1; f.datatype = f.FLOAT32;
    c.fields.push_back(f);
  }
  c.data.resize(c.height*c.row_step, 0xa7);
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto start = (i/c.width)*c.row_step+(i%c.width)*c.point_step;
    for (unsigned j = 0; j < 3; ++j) {
      float value = points[i][(j+2)%3];
      std::uint32_t bits;
      std::memcpy(&bits,&value,4);
      for (unsigned k = 0; k < 4; ++k) c.data[start+j*4+k] = (bits >> (8*(big ? 3-k : k))) & 255;
    }
  }
  return c;
}

TEST(Preprocessing, ByteOrderPaddingSourceIdentityAndTransform) {
  for (bool big : {false,true}) {
    auto c = cloud({{1,2,3},{2,3,4},{3,4,5},{4,5,6}},big,2);
    auto transform = Eigen::Isometry3d::Identity();
    transform.translation() = Eigen::Vector3d(.1,-.2,.3);
    transform.linear() = Eigen::AngleAxisd(M_PI/2,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    auto result = rp::preprocess(c,transform,{},.05,20,.001);
    ASSERT_TRUE(result.valid);
    ASSERT_EQ(result.points.size(),4u);
    EXPECT_TRUE(result.sensor_origin_body.isApprox(Eigen::Vector3d(.1,-.2,.3)));
    EXPECT_TRUE(result.points[0].sensor.isApprox(Eigen::Vector3d(1,2,3)));
    EXPECT_TRUE(result.points[0].body.isApprox(Eigen::Vector3d(-1.9,.8,3.3)));
    auto filtered = rp::filtered_cloud(c,result);
    EXPECT_EQ(filtered.header,c.header);
    EXPECT_EQ(filtered.fields,c.fields);
    EXPECT_EQ(filtered.is_bigendian,c.is_bigendian);
    EXPECT_EQ(filtered.width,4u);
    for (std::size_t i=0;i<4;++i) {
      EXPECT_EQ(result.points[i].source_index,i);
      const auto offset=(i/c.width)*c.row_step+(i%c.width)*c.point_step;
      EXPECT_TRUE(std::equal(c.data.begin()+offset,c.data.begin()+offset+c.point_step,
                             filtered.data.begin()+i*c.point_step));
    }
  }
}

TEST(Preprocessing, RangeBoundariesNonfiniteAndAccounting) {
  const float nan=std::numeric_limits<float>::quiet_NaN(), inf=std::numeric_limits<float>::infinity();
  auto c=cloud({{.125,0,0},{2,0,0},{.124,0,0},{2.01,0,0},{nan,0,0},{0,inf,0}});
  auto scan=rp::preprocess(c,Eigen::Isometry3d::Identity(),{},.125,2,.001);
  ASSERT_TRUE(scan.valid);
  EXPECT_EQ(scan.counts.input,6u);
  EXPECT_EQ(scan.counts.retained,2u);
  EXPECT_EQ(scan.counts.nonfinite,2u);
  EXPECT_EQ(scan.counts.below_min,1u);
  EXPECT_EQ(scan.counts.above_max,1u);
  EXPECT_EQ(scan.points[0].source_index,0u);
  EXPECT_EQ(scan.points[1].source_index,1u);
}

TEST(Preprocessing, RejectMalformedSchemas) {
  auto good=cloud({{1,0,0}});
  for (int fault=0;fault<10;++fault) {
    auto c=good;
    if(fault==0) c.height=0;
    if(fault==1) c.row_step=1;
    if(fault==2) c.data.pop_back();
    if(fault==3) c.fields.pop_back();
    if(fault==4) c.fields[0].count=2;
    if(fault==5) c.fields[0].datatype=c.fields[0].FLOAT64;
    if(fault==6) c.fields[0].offset=c.point_step;
    if(fault==7) c.fields.push_back(c.fields[0]);
    if(fault==8) c.fields[0].offset=c.fields[1].offset;
    if(fault==9) {c.width=0xffffffff;c.height=0xffffffff;}
    rp::Layout layout;
    EXPECT_FALSE(rp::validate_cloud(c,layout).empty()) << fault;
    EXPECT_FALSE(rp::preprocess(c,Eigen::Isometry3d::Identity(),{},.05,10,.001).valid);
  }
}

TEST(Preprocessing, EmptyInvalidAndSelfOnlyAreDistinct) {
  auto empty=cloud({});
  auto result=rp::preprocess(empty,Eigen::Isometry3d::Identity(),{},.05,10,.001);
  EXPECT_FALSE(result.valid); EXPECT_EQ(result.reason,"empty_raw");
  auto bad=cloud({{std::numeric_limits<float>::infinity(),0,0}});
  result=rp::preprocess(bad,Eigen::Isometry3d::Identity(),{},.05,10,.001);
  EXPECT_FALSE(result.valid); EXPECT_EQ(result.reason,"no_valid_returns");
  EXPECT_THROW(rp::filtered_cloud(bad,result),std::invalid_argument);
  rp::Volume v{"base_link",rp::Shape::Box,Eigen::Vector3d(4,4,4)};
  result=rp::preprocess(cloud({{1,0,0}}),Eigen::Isometry3d::Identity(),{{v}},.05,10,.001);
  EXPECT_TRUE(result.valid); EXPECT_EQ(result.reason,"valid_self_only");
  EXPECT_EQ(result.counts.self,1u); EXPECT_TRUE(result.points.empty());
}

TEST(Preprocessing, InvalidParametersFail) {
  const auto c=cloud({{1,0,0}});
  EXPECT_THROW(rp::preprocess(c,Eigen::Isometry3d::Identity(),{},0,10,.001),std::invalid_argument);
  EXPECT_THROW(rp::preprocess(c,Eigen::Isometry3d::Identity(),{},2,1,.001),std::invalid_argument);
  EXPECT_THROW(rp::preprocess(c,Eigen::Isometry3d::Identity(),{},.05,10,-.001),std::invalid_argument);
}
