#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>
#include <cmath>
#include <stdexcept>

namespace rover_localization {
using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Vector6 = Eigen::Matrix<double, 6, 1>;

inline Eigen::Matrix3d skew(const Eigen::Vector3d &v) {
  Eigen::Matrix3d out;
  out << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return out;
}

inline void validate_covariance(const Matrix6 &P) {
  if (!P.allFinite() || P.cwiseAbs().maxCoeff() == 0)
    throw std::invalid_argument("missing or nonfinite covariance");
  const double scale = P.cwiseAbs().maxCoeff();
  if ((P-P.transpose()).cwiseAbs().maxCoeff() > 1e-8 * scale)
    throw std::invalid_argument("asymmetric covariance");
  Eigen::SelfAdjointEigenSolver<Matrix6> eigen(0.5*(P/scale+(P/scale).transpose()));
  if (eigen.info() != Eigen::Success || eigen.eigenvalues().minCoeff() < -1e-10)
    throw std::invalid_argument("covariance is not positive semidefinite");
}

struct Estimate {
  Eigen::Vector3d position;
  Eigen::Quaterniond orientation;
  Vector6 twist;
  Matrix6 pose_covariance;
  Matrix6 twist_covariance;
};

// Fixed transform I_T_B: base coordinates -> IMU coordinates, from robot model.
inline Estimate to_body(const Estimate &input, const Eigen::Isometry3d &imu_T_base) {
  if (!input.position.allFinite() || !input.orientation.coeffs().allFinite() ||
      std::abs(input.orientation.squaredNorm()-1) > 1e-5 || !input.twist.allFinite())
    throw std::invalid_argument("invalid pose or twist");
  validate_covariance(input.pose_covariance);
  validate_covariance(input.twist_covariance);
  const Eigen::Matrix3d R = input.orientation.normalized().toRotationMatrix();
  const Eigen::Matrix3d B_R_I = imu_T_base.rotation().transpose();
  const Eigen::Vector3d r = imu_T_base.translation();
  Estimate out;
  out.position = input.position + R*r;
  out.orientation = (input.orientation.normalized()*Eigen::Quaterniond(imu_T_base.rotation())).normalized();
  Matrix6 pose_J = Matrix6::Identity();
  pose_J.block<3,3>(0,3) = -skew(R*r);  // fixed-axis world orientation errors
  Matrix6 twist_J = Matrix6::Zero();
  twist_J.block<3,3>(0,0) = B_R_I;
  twist_J.block<3,3>(0,3) = -B_R_I*skew(r);
  twist_J.block<3,3>(3,3) = B_R_I;
  out.twist = twist_J*input.twist;
  out.pose_covariance = pose_J*input.pose_covariance*pose_J.transpose();
  out.twist_covariance = twist_J*input.twist_covariance*twist_J.transpose();
  if (!out.position.allFinite() || !out.twist.allFinite() ||
      !out.pose_covariance.allFinite() || !out.twist_covariance.allFinite())
    throw std::invalid_argument("body projection overflow");
  return out;
}
}  // namespace rover_localization
