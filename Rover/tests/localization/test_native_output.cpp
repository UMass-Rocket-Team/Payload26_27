#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>
#include <random>
#include "rover_odometry_output.hpp"
using Eigen::Vector3d;
using Eigen::Matrix3d;
using Eigen::Quaterniond;
using Eigen::AngleAxisd;
using Matrix24=Eigen::Matrix<double,24,24>;
using Matrix6=Eigen::Matrix<double,6,6>;
static Matrix3d rotation() {
 return (AngleAxisd(.7,Vector3d::UnitZ())*AngleAxisd(-.4,Vector3d::UnitY())*AngleAxisd(.2,Vector3d::UnitX())).toRotationMatrix();
}
static nav_msgs::msg::Odometry native() {
 nav_msgs::msg::Odometry m;m.header.frame_id="camera_init";m.child_frame_id="aft_mapped";
 m.header.stamp.sec=17;m.header.stamp.nanosec=12345;
 m.pose.pose.position.x=1;m.pose.pose.position.y=2;m.pose.pose.position.z=3;
 Quaterniond q(rotation());m.pose.pose.orientation.x=q.x();m.pose.pose.orientation.y=q.y();
 m.pose.pose.orientation.z=q.z();m.pose.pose.orientation.w=q.w();
 m.twist.twist.angular.x=.1;m.twist.twist.angular.y=-.2;m.twist.twist.angular.z=.5;
 return m;
}
static Matrix6 covariance(const std::array<double,36>& a) {
 Matrix6 result;for(int i=0;i<6;++i)for(int j=0;j<6;++j)result(i,j)=a[6*i+j];return result;
}
TEST(NativeOutput, PreservesPoseFramesAndExactStampAndUsesActiveBias) {
 auto m=native();const Vector3d v(.2,-.1,.3),bias(.01,-.02,.03);
 auto out=rover_output::project(m,rotation(),v,bias,Matrix24::Identity()*.01,.01);
 EXPECT_EQ(out.header,m.header);EXPECT_EQ(out.child_frame_id,m.child_frame_id);
 EXPECT_EQ(out.pose.pose,m.pose.pose);
 Vector3d body=rotation().transpose()*v;
 EXPECT_NEAR(out.twist.twist.linear.x,body.x(),1e-14);
 EXPECT_NEAR(out.twist.twist.linear.y,body.y(),1e-14);
 EXPECT_NEAR(out.twist.twist.linear.z,body.z(),1e-14);
 EXPECT_NEAR(out.twist.twist.angular.x,.09,1e-14);
 EXPECT_NEAR(out.twist.twist.angular.y,-.18,1e-14);
 EXPECT_NEAR(out.twist.twist.angular.z,.47,1e-14);
 EXPECT_NE(out.pose.covariance,m.pose.covariance);EXPECT_NE(out.twist.covariance,m.twist.covariance);
}
TEST(NativeOutput, ActiveStateProjectionCovarianceMatchesNumericalDerivatives) {
 const auto R=rotation();const Vector3d v(.2,.1,-.3),bias(.01,.02,-.01);
 auto m=native();Matrix24 L=Matrix24::Identity();L(0,4)=.2;L(13,3)=-.4;L(17,12)=.3;
 Matrix24 P=L*L.transpose()*.01;Eigen::Matrix<double,6,24> Jp,Jt;
 const double eps=1e-6;
 for(int j=0;j<24;++j) {
   Vector3d vp=v,vm=v,bp=bias,bm=bias;Matrix3d Rp=R,Rm=R;
   if(j>=3&&j<6) {Rp=R*AngleAxisd(eps,Vector3d::Unit(j-3)).toRotationMatrix();Rm=R*AngleAxisd(-eps,Vector3d::Unit(j-3)).toRotationMatrix();}
   if(j>=12&&j<15){vp(j-12)+=eps;vm(j-12)-=eps;}
   if(j>=15&&j<18){bp(j-15)+=eps;bm(j-15)-=eps;}
   const auto plus=rover_output::project(m,Rp,vp,bp,P,0.01),minus=rover_output::project(m,Rm,vm,bm,P,0.01);
   Eigen::Matrix<double,6,1> tp,tm;
   tp<<plus.twist.twist.linear.x,plus.twist.twist.linear.y,plus.twist.twist.linear.z,plus.twist.twist.angular.x,plus.twist.twist.angular.y,plus.twist.twist.angular.z;
   tm<<minus.twist.twist.linear.x,minus.twist.twist.linear.y,minus.twist.twist.linear.z,minus.twist.twist.angular.x,minus.twist.twist.angular.y,minus.twist.twist.angular.z;
   Jt.col(j)=(tp-tm)/(2*eps);Jp.col(j).setZero();
   if(j<3) Jp(j,j)=1;
   AngleAxisd delta(Rp*Rm.transpose());Jp.block<3,1>(3,j)=delta.axis()*delta.angle()/(2*eps);
 }
 auto out=rover_output::project(m,R,v,bias,P,.01);
 Matrix6 noise=Matrix6::Zero();noise.block<3,3>(3,3)=.01*Matrix3d::Identity();
 EXPECT_TRUE(covariance(out.pose.covariance).isApprox(Jp*P*Jp.transpose(),1e-8));
 EXPECT_TRUE(covariance(out.twist.covariance).isApprox(2*(Jt*P*Jt.transpose()+noise),1e-8));
 EXPECT_GT((covariance(out.twist.covariance).block<3,3>(0,3).norm()),.0001);
}
TEST(NativeOutput, ConservativeCovarianceCoversCorrelatedGyroAndStateErrors) {
 std::mt19937 gen(731);std::normal_distribution<double> normal;
 const Matrix3d R=rotation();const Vector3d v(.3,.2,.1),body=R.transpose()*v;
 Eigen::Matrix<double,6,27> J=Eigen::Matrix<double,6,27>::Zero();
 J.block<3,3>(0,3)=rover_output::skew(body);J.block<3,3>(0,12)=R.transpose();
 J.block<3,3>(3,15)=-Matrix3d::Identity();J.block<3,3>(3,24)=Matrix3d::Identity();
 for(int k=0;k<50;++k) {
   Eigen::Matrix<double,27,27> L;
   for(int i=0;i<27*27;++i)L.data()[i]=normal(gen)*.01;
   const Eigen::Matrix<double,27,27> joint=L*L.transpose();
   Matrix3d Q=joint.block<3,3>(24,24);
   const double variance=Eigen::SelfAdjointEigenSolver<Matrix3d>(Q).eigenvalues().maxCoeff();
   auto out=rover_output::project(native(),R,v,Vector3d::Zero(),joint.block<24,24>(0,0),variance);
   Matrix6 difference=covariance(out.twist.covariance)-J*joint*J.transpose();
   EXPECT_GE(Eigen::SelfAdjointEigenSolver<Matrix6>(difference).eigenvalues().minCoeff(),-1e-12);
 }
}
