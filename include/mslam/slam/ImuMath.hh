#pragma once

#include "msensor/interface/IImu.hh"
#include <Eigen/Dense>
#include <optional>

namespace mslam {

inline constexpr double k_gravity_mps2 = 9.80665;

/**
 * @brief Rotate a body-frame accelerometer sample into the world frame and
 *        remove gravity.
 *
 * @param rotation Rotation matrix of the body in the world frame.
 * @param acceleration_scale Scale applied to the raw accelerometer reading.
 */
Eigen::Vector3d
gravityCompensatedWorldAcceleration(const Eigen::Matrix3d &rotation,
                                    const msensor::IMUData &imu_data,
                                    double acceleration_scale);

/// As gravityCompensatedWorldAcceleration(), with the body orientation given
/// as Euler angles (rx, ry, rz).
Eigen::Vector3d
toGravityCompensatedWorldAcceleration(const Eigen::Vector3d &euler_rotation,
                                      const msensor::IMUData &imu_data,
                                      double acceleration_scale);

/**
 * @brief Estimate roll and pitch (x, y) from the gravity direction measured
 *        by the accelerometer.
 *
 * @return std::nullopt if the measured acceleration is not finite or too small
 *         to define a direction.
 */
std::optional<Eigen::Vector2d>
estimateGravityAlignedRollPitch(const msensor::IMUData &imu_data);

/// Heading of a body orientation: the direction of the body's x axis in the
/// world's horizontal plane, atan2(R(1,0), R(0,0)) (the ZYX yaw). It is not
/// mslam's Euler rz: with R = Rx(rx) * Ry(ry) * Rz(rz), yaw is the innermost
/// rotation and equals the heading only when roll and pitch are zero.
/// Undefined (any value) when the x axis is vertical.
double headingOf(const Eigen::Matrix3d &rotation);

/**
 * @brief The orientation with a given heading whose gravity direction matches
 *        a measured specific force: R = Rz(heading) * Ry(theta) * Rx(phi) with
 *        phi = atan2(f_y, f_z) and theta = atan2(-f_x, hypot(f_y, f_z)).
 *
 * R^T e_z is parallel to the specific force (the body-frame "up" an
 * accelerometer at rest measures) and headingOf(R) is @p heading, both exact
 * to rounding. Writing the heading into mslam's Euler rz next to the
 * accelerometer's roll and pitch is not: with R = Rx * Ry * Rz the yaw is
 * innermost, so that tilts gravity (by 10 deg for a 5/5 deg tilt at a 90 deg
 * heading, by 39 deg for 20/20 deg). Callers convert the result with
 * rotationToEuler().
 *
 * @param heading Radians, in the horizontal plane of the world frame (z up).
 * @param specific_force Body-frame accelerometer mean at rest, any unit.
 * @return std::nullopt when @p heading or the force is not finite, when the
 *         force norm is below 1e-3 (no direction), or when the body's x axis
 *         is within 5 degrees of vertical, i.e. the force's (y, z) part is
 *         less than sin(5 deg) of its norm: the heading is not defined there.
 */
std::optional<Eigen::Matrix3d>
rotationFromHeadingAndGravity(double heading,
                              const Eigen::Vector3d &specific_force);

} // namespace mslam
