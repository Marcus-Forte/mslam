#include "mslam/slam/ImuExtrinsic.hh"

#include "mslam/slam/Transform.hh"

#include <cmath>
#include <stdexcept>

namespace mslam {

ImuToLidar::ImuToLidar(const ImuExtrinsic &extrinsic, double acceleration_scale)
    : rotation_(eulerToRotation(Eigen::Vector3d(extrinsic.rotation[0],
                                                extrinsic.rotation[1],
                                                extrinsic.rotation[2]))),
      translation_(extrinsic.translation[0], extrinsic.translation[1],
                   extrinsic.translation[2]),
      acceleration_scale_(acceleration_scale) {
  if (!std::isfinite(acceleration_scale) || acceleration_scale <= 0.0) {
    throw std::invalid_argument(
        "ImuToLidar: the acceleration scale must be finite and > 0");
  }
  if (!rotation_.allFinite() || !translation_.allFinite()) {
    throw std::invalid_argument("ImuToLidar: the extrinsic must be finite");
  }
}

msensor::IMUData ImuToLidar::convert(const msensor::IMUData &sample) {
  const Eigen::Vector3d omega =
      rotation_ * Eigen::Vector3d(sample.gx, sample.gy, sample.gz);
  const Eigen::Vector3d force =
      rotation_ * Eigen::Vector3d(sample.ax, sample.ay, sample.az);

  // m/s^2 at the IMU relative to the LiDAR origin, body frame.
  Eigen::Vector3d lever = omega.cross(omega.cross(translation_));
  const std::uint64_t stamp = sample.header.timestamp;
  if (previous_ns_ && stamp > *previous_ns_ &&
      stamp - *previous_ns_ <= kMaxDifferenceGapNs) {
    const double dt = 1e-9 * static_cast<double>(stamp - *previous_ns_);
    lever += ((omega - previous_omega_) / dt).cross(translation_);
  }
  previous_ns_ = stamp;
  previous_omega_ = omega;

  const Eigen::Vector3d converted = force - lever / acceleration_scale_;
  msensor::IMUData out = sample;
  out.gx = static_cast<float>(omega.x());
  out.gy = static_cast<float>(omega.y());
  out.gz = static_cast<float>(omega.z());
  out.ax = static_cast<float>(converted.x());
  out.ay = static_cast<float>(converted.y());
  out.az = static_cast<float>(converted.z());
  return out;
}

void ImuToLidar::reset() {
  previous_ns_.reset();
  previous_omega_.setZero();
}

std::optional<ImuToLidar>
makeImuToLidar(const std::optional<ImuExtrinsic> &extrinsic,
               double acceleration_scale) {
  if (!extrinsic) {
    return std::nullopt;
  }
  return ImuToLidar(*extrinsic, acceleration_scale);
}

} // namespace mslam
