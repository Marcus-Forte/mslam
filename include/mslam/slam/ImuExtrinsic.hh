#pragma once

#include "msensor/interface/IImu.hh"
#include "mslam/config/Configuration.hh"

#include <Eigen/Dense>
#include <cstdint>
#include <optional>

namespace mslam {

/**
 * @brief Converts IMU samples to what an IMU at the LiDAR origin, with the
 * LiDAR's axes, would have measured (config `imu_extrinsic`).
 *
 * With R the IMU's rotation in the LiDAR frame and r the IMU's position in the
 * LiDAR frame (ImuExtrinsic), a sample (omega_I, f_I) becomes
 *
 *   omega_L = R omega_I
 *   f_L     = R f_I - (omega_dot x r + omega_L x (omega_L x r)) / scale
 *
 * The angular velocity is the same at every point of a rigid body, so the lever
 * arm only changes the specific force: the IMU sits at p_L + R_world r, so its
 * acceleration is the LiDAR origin's plus the tangential and centripetal terms
 * above (body-frame omega). `scale` is `imu_acceleration_scale`, so the sample
 * stays in the sensor's units. omega_dot is the backward difference
 * (omega_k - omega_{k-1}) / dt of the converted gyro, the derivative over the
 * interval Slam::Predict integrates sample k over. It is left out for the first
 * sample, after a reset, and when the stamps are not increasing or more than
 * kMaxDifferenceGapNs apart. The gyro bias is not subtracted (a few mrad/s
 * against rad/s of motion).
 *
 * Absent extrinsic: the pipeline does not construct one, so the samples are
 * untouched. A zero extrinsic converts every sample to itself bit for bit.
 * Measured 2026-12-19 on the Mid-360 (r = 5 cm): about 1 % of the first-round
 * correction, see docs/engineering_notes.md "IMU extrinsic".
 */
class ImuToLidar {
public:
  /// No tangential term across a gap longer than this (50 ms, 10 samples at
  /// the Mid-360's 200 Hz).
  static constexpr std::uint64_t kMaxDifferenceGapNs = 50'000'000;

  /// \throws std::invalid_argument if @p acceleration_scale is not finite and
  ///         > 0, or the extrinsic is not finite.
  ImuToLidar(const ImuExtrinsic &extrinsic, double acceleration_scale);

  /// The sample in the LiDAR frame; the header is kept.
  msensor::IMUData convert(const msensor::IMUData &sample);

  /// Forgets the previous sample (the next one has no tangential term).
  void reset();

  const Eigen::Matrix3d &rotation() const { return rotation_; }
  const Eigen::Vector3d &translation() const { return translation_; }

private:
  Eigen::Matrix3d rotation_;
  Eigen::Vector3d translation_;
  double acceleration_scale_;
  std::optional<std::uint64_t> previous_ns_;
  Eigen::Vector3d previous_omega_ = Eigen::Vector3d::Zero();
};

/// An ImuToLidar for @p extrinsic, or none when it is absent (the samples are
/// then used as they are).
std::optional<ImuToLidar>
makeImuToLidar(const std::optional<ImuExtrinsic> &extrinsic,
               double acceleration_scale);

} // namespace mslam
