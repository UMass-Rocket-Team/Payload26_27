#include <gtest/gtest.h>
#include "rover_localization/odometry.hpp"
#include <random>
namespace rl=rover_localization;
using Eigen::Vector3d;
using Eigen::Matrix3d;
using Eigen::Isometry3d;
using Eigen::Quaterniond;
using Eigen::AngleAxisd;
static Matrix3d rotation(double a,double b,double c) {
  return (AngleAxisd(c,Vector3d::UnitZ())*AngleAxisd(b,Vector3d::UnitY())*AngleAxisd(a,Vector3d::UnitX())).toRotationMatrix();
}
static rl::Estimate sample() {
  rl::Estimate value;
  value.position << 1,2,3;
  value.orientation=Quaterniond(rotation(.2,-.45,.9));
  value.twist << .3,-.1,.2,.4,-.2,.8;
  rl::Matrix6 L=rl::Matrix6::Identity();
  L(1,0)=.2;L(4,1)=-.3;L(5,2)=.4;L(0,3)=.2;
  value.pose_covariance=L*L.transpose()*.01;
  value.twist_covariance=L.transpose()*L*.03;
  return value;
}
TEST(BodyOdometry, IdentityRetainsAllThreeDimensionsAndPitch) {
  auto in=sample();auto out=rl::to_body(in,Isometry3d::Identity());
  EXPECT_TRUE(in.position.isApprox(out.position,1e-14));
  EXPECT_TRUE(in.orientation.toRotationMatrix().isApprox(out.orientation.toRotationMatrix(),1e-14));
  EXPECT_GT(std::abs(out.orientation.y()),.1);
  EXPECT_TRUE(in.twist.isApprox(out.twist,1e-14));
  EXPECT_TRUE(in.pose_covariance.isApprox(out.pose_covariance,1e-14));
  EXPECT_TRUE(in.twist_covariance.isApprox(out.twist_covariance,1e-14));
}
TEST(BodyOdometry, ArbitraryTranslatedRotatedMountMatchesRigidBodyKinematics) {
  for(int k=0;k<30;++k) {
    Isometry3d W_B=Isometry3d::Identity(),B_I=Isometry3d::Identity();
    W_B.linear()=rotation(.1*k,-.02*k,.08*k);W_B.translation()<<1,-2,.4;
    B_I.linear()=rotation(.03*k,-.04*k,.09*k);B_I.translation()<<.2,-.15,.3;
    const Isometry3d W_I=W_B*B_I;
    const Vector3d vW(.15,-.05,.07),wW(.2,.3,.6);
    auto in=sample();in.position=W_I.translation();in.orientation=Quaterniond(W_I.rotation());
    in.twist.head<3>()=W_I.rotation().transpose()*(vW+wW.cross(W_B.rotation()*B_I.translation()));
    in.twist.tail<3>()=W_I.rotation().transpose()*wW;
    auto out=rl::to_body(in,B_I.inverse());
    EXPECT_TRUE(out.position.isApprox(W_B.translation(),1e-12));
    EXPECT_TRUE(out.orientation.toRotationMatrix().isApprox(W_B.rotation(),1e-12));
    EXPECT_TRUE(out.twist.head<3>().isApprox(W_B.rotation().transpose()*vW,1e-12));
    EXPECT_TRUE(out.twist.tail<3>().isApprox(W_B.rotation().transpose()*wW,1e-12));
  }
}
TEST(BodyOdometry, TurningOffsetImuDoesNotMakeStationaryBodyTranslate) {
  auto in=sample();in.orientation=Quaterniond::Identity();in.position<<.2,0,0;
  in.twist<<0,.2,0,0,0,1;
  Isometry3d I_B=Isometry3d::Identity();I_B.translation()<<-.2,0,0;
  auto out=rl::to_body(in,I_B);
  EXPECT_LT(out.position.norm(),1e-14);EXPECT_LT(out.twist.head<3>().norm(),1e-14);
  EXPECT_NEAR(out.twist(5),1,1e-14);
}
TEST(BodyOdometry, PoseAndTwistCovariancesMatchNumericalJacobianIncludingCrossTerms) {
  auto in=sample();Isometry3d mount=Isometry3d::Identity();
  mount.linear()=rotation(.3,-.5,.2);mount.translation()<<-.2,.4,.1;
  const auto nominal=rl::to_body(in,mount);rl::Matrix6 Jp,Jt;
  const double eps=1e-6;
  for(int j=0;j<6;++j) {
    auto plus=in,minus=in;
    if(j<3) {plus.position(j)+=eps;minus.position(j)-=eps;}
    else {
      Vector3d axis=Vector3d::Unit(j-3);
      plus.orientation=Quaterniond(AngleAxisd(eps,axis))*in.orientation;
      minus.orientation=Quaterniond(AngleAxisd(-eps,axis))*in.orientation;
    }
    const auto p=rl::to_body(plus,mount),m=rl::to_body(minus,mount);
    Jp.block<3,1>(0,j)=(p.position-m.position)/(2*eps);
    AngleAxisd delta(p.orientation*m.orientation.conjugate());
    Jp.block<3,1>(3,j)=delta.axis()*delta.angle()/(2*eps);
    plus=in;minus=in;plus.twist(j)+=eps;minus.twist(j)-=eps;
    Jt.col(j)=(rl::to_body(plus,mount).twist-rl::to_body(minus,mount).twist)/(2*eps);
  }
  EXPECT_TRUE(nominal.pose_covariance.isApprox(Jp*in.pose_covariance*Jp.transpose(),1e-8));
  EXPECT_TRUE(nominal.twist_covariance.isApprox(Jt*in.twist_covariance*Jt.transpose(),1e-8));
  EXPECT_GT((nominal.twist_covariance.block<3,3>(0,3).norm()),.001);
}
TEST(BodyOdometry, InvalidStateAndUncertaintyAreRejected) {
  auto mount=Isometry3d::Identity();auto value=sample();
  value.orientation.coeffs().setZero();EXPECT_THROW(rl::to_body(value,mount),std::invalid_argument);
  value=sample();value.position.x()=NAN;EXPECT_THROW(rl::to_body(value,mount),std::invalid_argument);
  value=sample();value.twist(2)=INFINITY;EXPECT_THROW(rl::to_body(value,mount),std::invalid_argument);
  value=sample();value.pose_covariance.setZero();EXPECT_THROW(rl::to_body(value,mount),std::invalid_argument);
  value=sample();value.twist_covariance(0,0)=-1;EXPECT_THROW(rl::to_body(value,mount),std::invalid_argument);
  value=sample();value.pose_covariance(0,2)=.9;EXPECT_THROW(rl::to_body(value,mount),std::invalid_argument);
  value=sample();value.pose_covariance(0,0)=NAN;EXPECT_THROW(rl::to_body(value,mount),std::invalid_argument);
}
TEST(BodyOdometry, CovarianceStaysPositiveSemidefiniteAcrossMounts) {
  std::mt19937 gen(137);std::normal_distribution<double> normal;
  for(int k=0;k<100;++k) {
    auto in=sample();rl::Matrix6 L;
    for(int i=0;i<36;++i) L.data()[i]=normal(gen);
    in.pose_covariance=L*L.transpose();in.twist_covariance=L.transpose()*L;
    Isometry3d mount=Isometry3d::Identity();mount.linear()=rotation(normal(gen),normal(gen),normal(gen));
    mount.translation()<<normal(gen),normal(gen),normal(gen);
    auto out=rl::to_body(in,mount);
    EXPECT_NO_THROW(rl::validate_covariance(out.pose_covariance));
    EXPECT_NO_THROW(rl::validate_covariance(out.twist_covariance));
  }
}
TEST(BodyOdometry, RejectsProjectionOverflow) {
  auto value=sample();value.twist.setConstant(1e308);
  Isometry3d mount=Isometry3d::Identity();mount.translation().setConstant(1e308);
  EXPECT_THROW(rl::to_body(value,mount),std::invalid_argument);
}
