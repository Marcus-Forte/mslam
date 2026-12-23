#include "mslam/slam/ImuPreintegration.hh"

#include <Eigen/Eigenvalues>
#include <cmath>

namespace mslam {

// --- SO(3) helpers ---

Eigen::Matrix3d
ImuPreintegrator::rightJacobianSO3(const Eigen::Vector3d &omega) {
  const double theta = omega.norm();
  if (theta < 1e-10) {
    return Eigen::Matrix3d::Identity();
  }
  const Eigen::Matrix3d omega_hat = hat(omega);
  const double s = std::sin(theta);
  const double c = std::cos(theta);
  return Eigen::Matrix3d::Identity() -
         ((1.0 - c) / (theta * theta)) * omega_hat +
         ((theta - s) / (theta * theta * theta)) * omega_hat * omega_hat;
}

// --- ImuPreintegrator ---

ImuPreintegrator::ImuPreintegrator(const ImuNoiseParams &noise,
                                   const Eigen::Vector3d &initial_gyro_bias,
                                   const Eigen::Vector3d &initial_accel_bias)
    : noise_(noise) {
  reset(initial_gyro_bias, initial_accel_bias);
}

void ImuPreintegrator::reset(const Eigen::Vector3d &gyro_bias,
                             const Eigen::Vector3d &accel_bias) {
  preintegrated_ = {};
  preintegrated_.bias_gyro = gyro_bias;
  preintegrated_.bias_accel = accel_bias;
  covariance_.setZero();
}

void ImuPreintegrator::integrate(const Eigen::Vector3d &gyro,
                                 const Eigen::Vector3d &accel, double dt) {
  PreintegratedImu &pre = preintegrated_;
  // Bias-corrected measurements
  const Eigen::Vector3d omega = gyro - pre.bias_gyro;
  const Eigen::Vector3d acc = accel - pre.bias_accel;

  // Incremental rotation
  const Eigen::Vector3d omega_dt = omega * dt;
  const Eigen::Matrix3d dR = expSO3(omega_dt);
  const Eigen::Matrix3d Jr = rightJacobianSO3(omega_dt);

  const Eigen::Matrix3d &delta_R = pre.delta_R; // of before this step
  // ── Covariance propagation ──────────────────────────────────────────────
  // State order in covariance: [dR(3), dv(3), dp(3), bg(3), ba(3)]
  // Discrete-time noise covariance
  Eigen::Matrix<double, 15, 15> F = Eigen::Matrix<double, 15, 15>::Identity();
  // dR row
  F.block<3, 3>(0, 0) = dR.transpose();
  F.block<3, 3>(0, 9) = -Jr * dt;
  // dv row
  F.block<3, 3>(3, 0) = -delta_R * hat(acc) * dt;
  F.block<3, 3>(3, 12) = -delta_R * dt;
  // dp row
  F.block<3, 3>(6, 0) = -0.5 * delta_R * hat(acc) * dt * dt;
  F.block<3, 3>(6, 3) = Eigen::Matrix3d::Identity() * dt;
  F.block<3, 3>(6, 12) = -0.5 * delta_R * dt * dt;

  Eigen::Matrix<double, 15, 15> Q = Eigen::Matrix<double, 15, 15>::Zero();
  const double ng2 = noise_.gyro_noise_density * noise_.gyro_noise_density;
  const double na2 = noise_.accel_noise_density * noise_.accel_noise_density;
  const double nbg2 =
      noise_.gyro_bias_random_walk * noise_.gyro_bias_random_walk;
  const double nba2 =
      noise_.accel_bias_random_walk * noise_.accel_bias_random_walk;
  Q.block<3, 3>(0, 0) = ng2 * dt * Eigen::Matrix3d::Identity();
  // Accelerometer white noise (density na) integrated over one step: the
  // velocity increment has variance na2*dt, and the position increment
  // (0.5*a*dt^2 from the acceleration noise) has variance na2*dt^3/4, with
  // cross-covariance with velocity na2*dt^2/2.
  Q.block<3, 3>(3, 3) = na2 * dt * Eigen::Matrix3d::Identity();
  Q.block<3, 3>(6, 6) = 0.25 * na2 * dt * dt * dt * Eigen::Matrix3d::Identity();
  Q.block<3, 3>(3, 6) = 0.5 * na2 * dt * dt * Eigen::Matrix3d::Identity();
  Q.block<3, 3>(6, 3) = Q.block<3, 3>(3, 6);
  Q.block<3, 3>(9, 9) = nbg2 * dt * Eigen::Matrix3d::Identity();
  Q.block<3, 3>(12, 12) = nba2 * dt * Eigen::Matrix3d::Identity();

  covariance_ = F * covariance_ * F.transpose() + Q;

  // ── Bias-correction Jacobians ───────────────────────────────────────────
  // J_p_bg update must use pre-update J_v_bg
  pre.J_p_bg +=
      pre.J_v_bg * dt - 0.5 * pre.delta_R * hat(acc) * pre.J_R_bg * dt * dt;
  pre.J_p_ba += pre.J_v_ba * dt - 0.5 * pre.delta_R * dt * dt;
  pre.J_v_bg -= pre.delta_R * hat(acc) * pre.J_R_bg * dt;
  pre.J_v_ba -= pre.delta_R * dt;
  pre.J_R_bg = dR.transpose() * pre.J_R_bg - Jr * dt;

  // ── Preintegrated deltas ────────────────────────────────────────────────
  pre.delta_p += pre.delta_v * dt + 0.5 * pre.delta_R * acc * dt * dt;
  pre.delta_v += pre.delta_R * acc * dt;
  pre.delta_R = pre.delta_R * dR;
  pre.dt += dt;
}

Eigen::Matrix<double, 15, 15> ImuPreintegrator::sqrtInformation() const {
  // Regularize covariance for numerical stability
  Eigen::Matrix<double, 15, 15> cov = covariance_;
  cov.diagonal().array() += 1e-10;

  // Compute information = cov^{-1}, then matrix square root
  const Eigen::Matrix<double, 15, 15> info = cov.inverse();

  // Use LLT decomposition: info = L * L^T, sqrt_info = L^T
  Eigen::LLT<Eigen::Matrix<double, 15, 15>> llt(info);
  if (llt.info() != Eigen::Success) {
    // Fallback: use diagonal sqrt of information
    return info.diagonal().cwiseSqrt().asDiagonal();
  }
  return llt.matrixU();
}

} // namespace mslam
