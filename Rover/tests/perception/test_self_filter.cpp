#include "rover_perception/self_filter.hpp"
#include <gtest/gtest.h>

namespace rp=rover_perception;

TEST(SelfFilter, FiniteBoxAndMinimalPaddingPreserveExternalPoints) {
  rp::Volume v{"base_link",rp::Shape::Box,Eigen::Vector3d(.225,.085,.085)};
  const std::vector<rp::ResolvedVolume> volumes={{v}};
  EXPECT_TRUE(rp::inside_rover({0,0,0},volumes,.001));
  EXPECT_TRUE(rp::inside_rover({.113,0,0},volumes,.001));
  EXPECT_FALSE(rp::inside_rover({.114,0,0},volumes,.001));
  EXPECT_FALSE(rp::inside_rover({0,0,.044},volumes,.001));
  EXPECT_FALSE(rp::inside_rover({0,0,1},volumes,.001));
}

TEST(SelfFilter, CylinderSphereAndMovingFrame) {
  rp::Volume cylinder{"left_wheel",rp::Shape::Cylinder,Eigen::Vector3d(.0275,.020,0)};
  rp::ResolvedVolume moved{cylinder};
  Eigen::Isometry3d body_from_volume=Eigen::Isometry3d::Identity();
  body_from_volume.translation()=Eigen::Vector3d(.075,.0545,-.025);
  body_from_volume.linear()=Eigen::AngleAxisd(M_PI/2,Eigen::Vector3d::UnitX()).toRotationMatrix();
  moved.volume_from_body=body_from_volume.inverse();
  EXPECT_TRUE(rp::inside_rover({.075,.0545,-.025},{moved},.001));
  EXPECT_FALSE(rp::inside_rover({.075,.070,-.025},{moved},.001));
  EXPECT_FALSE(rp::inside_rover({.075,.0545,.005},{moved},.001));
  rp::Volume sphere{"base_link",rp::Shape::Sphere,Eigen::Vector3d(.02,0,0)};
  EXPECT_TRUE(rp::inside_rover({.021,0,0},{{sphere}},.001));
  EXPECT_FALSE(rp::inside_rover({.022,0,0},{{sphere}},.001));
  rp::Volume box{"rotating_marker",rp::Shape::Box,Eigen::Vector3d(.08,.01,.01)};
  rp::ResolvedVolume marker{box};
  EXPECT_TRUE(rp::inside_rover({.03,0,0},{marker},0));
  marker.volume_from_body.linear()=Eigen::AngleAxisd(M_PI/2,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  EXPECT_FALSE(rp::inside_rover({.03,0,0},{marker},0));
  EXPECT_TRUE(rp::inside_rover({0,.03,0},{marker},0));
}

TEST(SelfFilter, InvalidGeometryFails) {
  rp::Volume v{"base_link",rp::Shape::Box,Eigen::Vector3d(1,1,1)};
  EXPECT_NO_THROW(rp::validate_volume(v));
  v.dimensions.x()=-1;
  EXPECT_THROW(rp::validate_volume(v),std::invalid_argument);
  v.dimensions.x()=1;
  v.link_from_volume.linear()(0,0)=2;
  EXPECT_THROW(rp::validate_volume(v),std::invalid_argument);
}
