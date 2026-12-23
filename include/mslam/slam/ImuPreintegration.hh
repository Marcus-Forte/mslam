#pragma once

#include "mslam/slam/ImuMath.hh"
#include "mslam/slam/SO3.hh"

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>

namespace mslam {

/**
 * @brief Navigation state at one end of a preintegration interval, as
 * preintegrationResidual() reads it: the IMU factor builds one from its pose
 * storage and its extras (velocity and biases).
 */
struct ImuState {
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
  Eigen::Vector3d accel_bias = Eigen::Vector3d::Zero();
};

/**
 * @brief Noise parameters for IMU preintegration covariance propagation.
 */
struct ImuNoiseParams {
  double gyro_noise_density = 1e-3;     // rad/s/√Hz
  double accel_noise_density = 1e-2;    // m/s²/√Hz
  double gyro_bias_random_walk = 1e-4;  // rad/s²/√Hz
  double accel_bias_random_walk = 1e-3; // m/s³/√Hz
};

/**
 * @brief The preintegrated measurement between two states: what the
 * preintegration residual needs, as a plain value.
 *
 * It is copied into the IMU factor (a moptim model), so it holds no pointer or
 * reference to host data, and everything that reads it
 * (preintegrationResidual() and the SO(3) helpers of SO3.hh) is inline, with no
 * Eigen::AngleAxis from a matrix (its arithmetic is written out in logSO3() and
 * must not change).
 */
struct PreintegratedImu {
  Eigen::Vector3d bias_gyro = Eigen::Vector3d::Zero(); ///< Linearization point.
  Eigen::Vector3d bias_accel =
      Eigen::Vector3d::Zero(); ///< Linearization point.
  Eigen::Matrix3d delta_R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d delta_v = Eigen::Vector3d::Zero();
  Eigen::Vector3d delta_p = Eigen::Vector3d::Zero();
  double dt = 0.0;
  Eigen::Matrix3d J_R_bg = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d J_v_bg = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d J_v_ba = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d J_p_bg = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d J_p_ba = Eigen::Matrix3d::Zero();
};

/// The 15-dimensional preintegration residual between two states:
/// [delta_R_error(3), delta_v_error(3), delta_p_error(3), bias_gyro_error(3),
///  bias_accel_error(3)].
inline Eigen::Matrix<double, 15, 1>
preintegrationResidual(const PreintegratedImu &pre, const ImuState &state_i,
                       const ImuState &state_j) {
  const Eigen::Vector3d gravity(0.0, 0.0, -k_gravity_mps2);

  const Eigen::Matrix3d R_i = state_i.rotation;
  const Eigen::Matrix3d R_j = state_j.rotation;
  const double dt = pre.dt;

  // First-order bias correction from linearization point
  const Eigen::Vector3d dbg = state_i.gyro_bias - pre.bias_gyro;
  const Eigen::Vector3d dba = state_i.accel_bias - pre.bias_accel;

  const Eigen::Matrix3d corrected_delta_R =
      pre.delta_R * expSO3(pre.J_R_bg * dbg);
  const Eigen::Vector3d corrected_delta_v =
      pre.delta_v + pre.J_v_bg * dbg + pre.J_v_ba * dba;
  const Eigen::Vector3d corrected_delta_p =
      pre.delta_p + pre.J_p_bg * dbg + pre.J_p_ba * dba;

  Eigen::Matrix<double, 15, 1> r;

  // Rotation residual: Log(delta_R_corrected^T * R_i^T * R_j)
  r.segment<3>(0) =
      logSO3(corrected_delta_R.transpose() * R_i.transpose() * R_j);

  // Velocity residual: R_i^T * (v_j - v_i - g*dt) - corrected_delta_v
  r.segment<3>(3) =
      R_i.transpose() * (state_j.velocity - state_i.velocity - gravity * dt) -
      corrected_delta_v;

  // Position residual: R_i^T * (p_j - p_i - v_i*dt - 0.5*g*dt²) -
  // corrected_delta_p
  r.segment<3>(6) =
      R_i.transpose() * (state_j.position - state_i.position -
                         state_i.velocity * dt - 0.5 * gravity * dt * dt) -
      corrected_delta_p;

  // Bias residuals (penalize drift from previous biases)
  r.segment<3>(9) = state_j.gyro_bias - state_i.gyro_bias;
  r.segment<3>(12) = state_j.accel_bias - state_i.accel_bias;

  return r;
}

/**
 * @brief IMU preintegration accumulator.
 *
 * Accumulates raw IMU measurements between two keyframes and produces
 * preintegrated rotation, velocity, and position deltas. Supports first-order
 * bias correction via stored Jacobians.
 */
class ImuPreintegrator {
public:
  explicit ImuPreintegrator(
      const ImuNoiseParams &noise,
      const Eigen::Vector3d &initial_gyro_bias = Eigen::Vector3d::Zero(),
      const Eigen::Vector3d &initial_accel_bias = Eigen::Vector3d::Zero());

  /// Integrate a single measurement with time step dt.
  void integrate(const Eigen::Vector3d &gyro, const Eigen::Vector3d &accel,
                 double dt);

  /// Reset accumulated state (e.g. after a new keyframe).
  void reset(const Eigen::Vector3d &gyro_bias,
             const Eigen::Vector3d &accel_bias);

  /// The preintegrated measurement as a value (what preintegrationResidual()
  /// reads).
  PreintegratedImu preintegrated() const {
    PreintegratedImu pre;
    pre.bias_gyro = bias_gyro_;
    pre.bias_accel = bias_accel_;
    pre.delta_R = delta_R_;
    pre.delta_v = delta_v_;
    pre.delta_p = delta_p_;
    pre.dt = dt_sum_;
    pre.J_R_bg = J_R_bg_;
    pre.J_v_bg = J_v_bg_;
    pre.J_v_ba = J_v_ba_;
    pre.J_p_bg = J_p_bg_;
    pre.J_p_ba = J_p_ba_;
    return pre;
  }

  /// Total integration time.
  double deltaTime() const { return dt_sum_; }

  /// Covariance of the preintegrated measurement (15x15).
  const Eigen::Matrix<double, 15, 15> &covariance() const {
    return covariance_;
  }

  /// Square-root information matrix for weighting residuals.
  Eigen::Matrix<double, 15, 15> sqrtInformation() const;

private:
  /// Right Jacobian of SO(3) as the propagation uses it: the identity below
  /// 1e-10 rad. Not mslam::rightJacobianSO3 (SO3.hh), which takes the series
  /// below 1e-5; the two differ on purpose.
  static Eigen::Matrix3d rightJacobianSO3(const Eigen::Vector3d &omega);

  ImuNoiseParams noise_;
  Eigen::Vector3d bias_gyro_;
  Eigen::Vector3d bias_accel_;

  // Preintegrated deltas
  Eigen::Matrix3d delta_R_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d delta_v_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d delta_p_ = Eigen::Vector3d::Zero();
  double dt_sum_ = 0.0;

  // Bias-correction Jacobians
  Eigen::Matrix3d J_R_bg_ = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d J_v_bg_ = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d J_v_ba_ = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d J_p_bg_ = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d J_p_ba_ = Eigen::Matrix3d::Zero();

  // Covariance (order: rotation, velocity, position, bias_gyro, bias_accel)
  Eigen::Matrix<double, 15, 15> covariance_ =
      Eigen::Matrix<double, 15, 15>::Zero();
};

} // namespace mslam
