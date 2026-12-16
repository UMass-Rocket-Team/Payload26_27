#include "rover_perception/ground_reference.hpp"
#include <Eigen/Geometry>
#include <gtest/gtest.h>
#include <limits>

namespace rp = rover_perception;

std_msgs::msg::Header acquisition() {
  std_msgs::msg::Header header;
  header.frame_id = "lidar_link";
  header.stamp.sec = 42; header.stamp.nanosec = 123;
  return header;
}

TEST(GroundReference, SignedHeightsAndOriginalAcquisitionContext) {
  const auto source = acquisition();
  const auto plane = rp::fixed_ground_reference(.0525, "base_link", source);
  EXPECT_TRUE(plane.valid);
  EXPECT_EQ(plane.header.frame_id, "base_link");
  EXPECT_EQ(plane.header.stamp, source.stamp);
  EXPECT_EQ(plane.acquisition_header, source);
  EXPECT_DOUBLE_EQ(plane.signed_height({1, 2, -.0525}), 0);
  EXPECT_NEAR(plane.signed_height({1, 2, -.0375}), .015, 1e-12);
  EXPECT_NEAR(plane.signed_height({1, 2, -.0575}), -.005, 1e-12);
  // Future estimators can supply another normalized plane through this interface.
  auto estimated = plane;
  estimated.normal = Eigen::Vector3d(0, 1, 1).normalized();
  EXPECT_NEAR(estimated.signed_height({0, 1, 0}), std::sqrt(.5)+.0525, 1e-12);
}

TEST(GroundReference, InvalidReferencesNeverBecomeZeroHeight) {
  rp::GroundReference missing;
  EXPECT_THROW(missing.signed_height({0,0,0}), std::invalid_argument);
  const auto nan = std::numeric_limits<double>::quiet_NaN();
  for (auto height : {0., -1., nan})
    EXPECT_THROW(rp::fixed_ground_reference(height,"base_link",acquisition()), std::invalid_argument);
  auto plane = rp::fixed_ground_reference(.0525,"base_link",std_msgs::msg::Header());
  EXPECT_FALSE(plane.valid);
  EXPECT_THROW(plane.signed_height({0,0,0}), std::invalid_argument);
  plane = rp::fixed_ground_reference(.0525,"base_link",acquisition());
  EXPECT_THROW(plane.signed_height({0,0,nan}), std::invalid_argument);
  plane.normal.z() = 2;
  EXPECT_THROW(plane.signed_height({0,0,0}), std::invalid_argument);
}

TEST(GroundReference, ControlledTiltExposesRangeDependentHeightErrorWithoutCompensation) {
  const auto plane = rp::fixed_ground_reference(.0525,"base_link",acquisition());
  for (const auto &axis : {Eigen::Vector3d::UnitX().eval(), Eigen::Vector3d::UnitY().eval()}) {
    for (double degrees : {-.1, .1, -.5, .5, -1., 1.}) {
      const double angle = degrees*M_PI/180;
      const Eigen::Matrix3d world_from_body = Eigen::AngleAxisd(angle,axis).toRotationMatrix();
      // Flat world ground projected into a tilted body. Body-relative horizontal
      // distance = 5 m, so the slope term is exactly distance*tan(angle).
      Eigen::Vector3d near(0,0,0), far(0,0,0);
      if (axis.x() == 1) far.y() = 5; else far.x() = 5;
      const auto normal = world_from_body.transpose()*Eigen::Vector3d::UnitZ();
      near.z() = -.0525/normal.z();
      far.z() = (-.0525-normal.x()*far.x()-normal.y()*far.y())/normal.z();
      EXPECT_NEAR(std::abs(plane.signed_height(far)-plane.signed_height(near)),
                  5*std::abs(std::tan(angle)),1e-12);
      EXPECT_TRUE(plane.valid);  // Valid nominal reference does not detect tilt.
    }
  }
}
