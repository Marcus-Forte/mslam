#pragma once

#include <Eigen/Dense>
#include <cmath>

// SO(3): the hat operator, the exponential and logarithm maps and the Jacobians
// of the exponential. SE3.hh builds the rigid motions on top of it.
namespace mslam {

/// The skew-symmetric matrix of @p v: hat(v) * w == v.cross(w).
template <class T>
inline Eigen::Matrix<T, 3, 3> hat(const Eigen::Matrix<T, 3, 1> &v) {
  Eigen::Matrix<T, 3, 3> m;
  m << T{0}, -v.z(), v.y(), v.z(), T{0}, -v.x(), -v.y(), v.x(), T{0};
  return m;
}

/// exp: so(3) -> SO(3).
inline Eigen::Matrix3d expSO3(const Eigen::Vector3d &omega) {
  const double theta = omega.norm();
  if (theta < 1e-10) {
    return Eigen::Matrix3d::Identity();
  }
  const Eigen::Vector3d axis = omega / theta;
  return Eigen::AngleAxisd(theta, axis).toRotationMatrix();
}

/// log: SO(3) -> so(3). Eigen::AngleAxisd(R) with its quaternion -> angle-axis
/// step written out: that step calls stableNorm() when the vector part is tiny.
/// Same arithmetic otherwise; for a vector part below machine epsilon the plain
/// norm replaces stableNorm().
inline Eigen::Vector3d logSO3(const Eigen::Matrix3d &R) {
  const Eigen::Quaterniond q(R);
  double n = q.vec().norm();
  if (n == 0.0) {
    return Eigen::Vector3d::Zero();
  }
  const double angle = 2.0 * std::atan2(n, std::abs(q.w()));
  if (q.w() < 0.0) {
    n = -n;
  }
  const Eigen::Vector3d axis = q.vec() / n;
  return axis * angle;
}

/// Right Jacobian of SO(3): Exp(phi + d) ~ Exp(phi) Exp(Jr(phi) d). The series
/// below 1e-5 rad. ImuPreintegrator::rightJacobianSO3 is a different function
/// on purpose.
inline Eigen::Matrix3d rightJacobianSO3(const Eigen::Vector3d &phi) {
  const double theta = phi.norm();
  const Eigen::Matrix3d W = hat(phi);
  if (theta < 1e-5) {
    return Eigen::Matrix3d::Identity() - 0.5 * W + (1.0 / 6.0) * W * W;
  }
  const double theta2 = theta * theta;
  return Eigen::Matrix3d::Identity() - ((1.0 - std::cos(theta)) / theta2) * W +
         ((theta - std::sin(theta)) / (theta2 * theta)) * W * W;
}

/// Inverse right Jacobian of SO(3): Log(Exp(phi) Exp(d)) ~ phi + Jr^-1(phi) d.
inline Eigen::Matrix3d rightJacobianInverseSO3(const Eigen::Vector3d &phi) {
  const double theta = phi.norm();
  const Eigen::Matrix3d W = hat(phi);
  if (theta < 1e-5) {
    return Eigen::Matrix3d::Identity() + 0.5 * W + (1.0 / 12.0) * W * W;
  }
  const double theta2 = theta * theta;
  return Eigen::Matrix3d::Identity() + 0.5 * W +
         (1.0 / theta2 -
          (1.0 + std::cos(theta)) / (2.0 * theta * std::sin(theta))) *
             W * W;
}

} // namespace mslam
