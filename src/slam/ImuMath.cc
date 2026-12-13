#include "mslam/slam/ImuMath.hh"
#include "mslam/slam/Transform.hh"
#include <cmath>

namespace mslam {

namespace {
constexpr double k_min_acceleration_norm_mps2 = 1e-3;
// sin(5 deg): a body x axis closer than 5 degrees to the vertical has no
// usable heading.
constexpr double k_sin_min_x_axis_tilt = 0.087155742747658174;
} // namespace

Eigen::Vector3d
gravityCompensatedWorldAcceleration(const Eigen::Matrix3d &rotation,
                                    const msensor::IMUData &imu_data,
                                    double acceleration_scale) {
  Eigen::Vector3d world_acceleration =
      rotation * (acceleration_scale *
                  Eigen::Vector3d(imu_data.ax, imu_data.ay, imu_data.az));
  world_acceleration.z() -= k_gravity_mps2;
  return world_acceleration;
}

Eigen::Vector3d
toGravityCompensatedWorldAcceleration(const Eigen::Vector3d &euler_rotation,
                                      const msensor::IMUData &imu_data,
                                      double acceleration_scale) {
  return gravityCompensatedWorldAcceleration(eulerToRotation(euler_rotation),
                                             imu_data, acceleration_scale);
}

std::optional<Eigen::Vector2d>
estimateGravityAlignedRollPitch(const msensor::IMUData &imu_data) {
  const Eigen::Vector3d body_acceleration(imu_data.ax, imu_data.ay,
                                          imu_data.az);
  const double acceleration_norm = body_acceleration.norm();
  if (!std::isfinite(acceleration_norm) ||
      acceleration_norm < k_min_acceleration_norm_mps2) {
    return std::nullopt;
  }

  const Eigen::Vector3d gravity_direction =
      body_acceleration / acceleration_norm;
  const double roll =
      std::atan2(gravity_direction.y(),
                 std::hypot(gravity_direction.x(), gravity_direction.z()));
  const double pitch =
      std::atan2(-gravity_direction.x(), gravity_direction.z());
  return Eigen::Vector2d(roll, pitch);
}

double headingOf(const Eigen::Matrix3d &rotation) {
  return std::atan2(rotation(1, 0), rotation(0, 0));
}

std::optional<Eigen::Matrix3d>
rotationFromHeadingAndGravity(double heading,
                              const Eigen::Vector3d &specific_force) {
  if (!std::isfinite(heading) || !specific_force.allFinite()) {
    return std::nullopt;
  }
  const double norm = specific_force.norm();
  if (!std::isfinite(norm) || norm < k_min_acceleration_norm_mps2) {
    return std::nullopt;
  }
  const double yz_norm = std::hypot(specific_force.y(), specific_force.z());
  if (yz_norm < k_sin_min_x_axis_tilt * norm) {
    return std::nullopt;
  }
  const double phi = std::atan2(specific_force.y(), specific_force.z());
  const double theta = std::atan2(-specific_force.x(), yz_norm);
  const Eigen::Matrix3d rotation =
      (Eigen::AngleAxisd(heading, Eigen::Vector3d::UnitZ()) *
       Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(phi, Eigen::Vector3d::UnitX()))
          .toRotationMatrix();
  return rotation;
}

} // namespace mslam
