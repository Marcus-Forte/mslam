#pragma once

#include "mslam/common/Points.hh"
#include "mslam/config/CameraConfig.hh"
#include "mslam/slam/Trajectory.hh"

#include <Eigen/Geometry>

#include <cstdint>
#include <optional>

namespace mslam {

/// The camera's pose in the LiDAR frame: maps a point of the camera (x right,
/// y down, z along the view) to the LiDAR's axes.
Eigen::Affine3d lidarFromCamera(const CameraCalibration &camera);

/// Where a point of the map is for the camera.
struct ImagePoint {
  float column = 0.0F; ///< pixels; the centre of the first one is 0
  float row = 0.0F;
  float depth = 0.0F; ///< m along the view; column and row need it positive
};

/// The camera at the time of one image: where it was and how it moved.
class CameraView {
public:
  /// The trajectory is not interpolated across a longer gap (four scans).
  static constexpr std::uint64_t kMaxPoseGapNs = 200'000'000;
  /// The motion is the one between this long before and after the image.
  static constexpr std::uint64_t kMotionHalfWindowNs = 25'000'000;

  /// The view of the image stamped @p stamp_ns, or nullopt if @p trajectory
  /// (stamped at the scan end) has no pose for it.
  static std::optional<CameraView> at(std::uint64_t stamp_ns,
                                      const CameraCalibration &camera,
                                      const Trajectory &trajectory);

  ImagePoint project(const Point &point) const {
    const Eigen::Vector3f seen =
        rotation_ * Eigen::Vector3f(point.x, point.y, point.z) + translation_;
    return {fx_ * seen.x() / seen.z() + cx_, fy_ * seen.y() / seen.z() + cy_,
            seen.z()};
  }

  /// How far off, in m on a surface at @p depth, its colour in this image is
  /// expected to be. Only to compare images: the turn and the travel during a
  /// typical exposure, and a typical error of the camera's attitude, both of
  /// which grow with the distance.
  float expectedError(float depth) const {
    return error_per_depth_ * depth + error_;
  }

private:
  CameraView() = default;

  Eigen::Matrix3f rotation_ = Eigen::Matrix3f::Identity(); ///< camera from map
  Eigen::Vector3f translation_ = Eigen::Vector3f::Zero();
  float fx_ = 0.0F;
  float fy_ = 0.0F;
  float cx_ = 0.0F;
  float cy_ = 0.0F;
  float error_per_depth_ = 0.0F;
  float error_ = 0.0F;
};

} // namespace mslam
