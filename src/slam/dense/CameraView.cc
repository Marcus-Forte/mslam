#include "mslam/slam/dense/CameraView.hh"

#include "mslam/slam/Transform.hh"

#include <cmath>

namespace mslam {

namespace {

// Not measured, and not critical: they weigh a fast turn against a distance.
constexpr double k_exposure_s = 0.02;
constexpr double k_attitude_error = 0.01; // rad

} // namespace

Eigen::Affine3d lidarFromCamera(const CameraCalibration &camera) {
  // The columns are the camera's x, y and z in the LiDAR frame when it looks
  // along the LiDAR's +x: x to the right is -y, y down is -z.
  Eigen::Matrix3d looking_forward;
  looking_forward << 0, 0, 1, //
      -1, 0, 0,               //
      0, -1, 0;
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  pose.linear() =
      eulerToRotation(Eigen::Vector3d(camera.rotation[0], camera.rotation[1],
                                      camera.rotation[2])) *
      looking_forward;
  pose.translation() = Eigen::Vector3d(
      camera.translation[0], camera.translation[1], camera.translation[2]);
  return pose;
}

std::optional<CameraView> CameraView::at(std::uint64_t stamp_ns,
                                         const CameraCalibration &camera,
                                         const Trajectory &trajectory) {
  const std::uint64_t time_ns =
      stamp_ns +
      static_cast<std::uint64_t>(std::llround(camera.time_offset_ms * 1e6));
  const auto pose = trajectory.poseAt(time_ns, kMaxPoseGapNs);
  if (!pose) {
    return std::nullopt;
  }
  const Eigen::Affine3d camera_from_map =
      (*pose * lidarFromCamera(camera)).inverse();
  CameraView view;
  view.rotation_ = camera_from_map.linear().cast<float>();
  view.translation_ = camera_from_map.translation().cast<float>();
  view.fx_ = static_cast<float>(camera.fx);
  view.fy_ = static_cast<float>(camera.fy);
  view.cx_ = static_cast<float>(camera.cx);
  view.cy_ = static_cast<float>(camera.cy);

  // At an end of the trajectory half the motion is missing, so it looks slower.
  const Eigen::Affine3d before =
      trajectory.poseAt(time_ns - kMotionHalfWindowNs, kMaxPoseGapNs)
          .value_or(*pose);
  const Eigen::Affine3d after =
      trajectory.poseAt(time_ns + kMotionHalfWindowNs, kMaxPoseGapNs)
          .value_or(*pose);
  const Eigen::Matrix3d turned = before.linear().transpose() * after.linear();
  const double travelled = (after.translation() - before.translation()).norm();
  const double exposures =
      k_exposure_s / (2.0 * static_cast<double>(kMotionHalfWindowNs) * 1e-9);
  view.error_per_depth_ = static_cast<float>(
      k_attitude_error + Eigen::AngleAxisd(turned).angle() * exposures);
  view.error_ = static_cast<float>(travelled * exposures);
  return view;
}

} // namespace mslam
