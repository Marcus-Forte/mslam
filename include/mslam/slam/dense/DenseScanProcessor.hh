#pragma once

#include "mslam/common/Points.hh"
#include "mslam/slam/Deskew.hh"
#include "mslam/slam/dense/DenseCloudParameters.hh"

#include "msensor/interface/IImu.hh"

#include <Eigen/Geometry>

#include <cstdint>
#include <vector>

namespace mslam {

/// One scan to its dense points: deskewed as Preprocessor::process does (when
/// `deskew && points_per_second > 0`, from the samples of the scan's window;
/// the scan as it is when there are none), the range and intensity filters,
/// then transformed by the scan-end pose. No voxel thinning. A miss (a point
/// exactly at (0, 0, 0), what the driver writes for no return) is never in the
/// result.
///
/// With `deskew_translation` the order is the translation path of the
/// preprocessor (selectRawPoints(), then deskewSelected(), the same functions);
/// without it the points go through deskewInto(), rotation only.
class DenseScanProcessor {
public:
  explicit DenseScanProcessor(const DenseCloudParameters &parameters)
      : parameters_(parameters) {}

  /// Rotation only (the motion of the other overload is a default one).
  bool process(const Scan &scan,
               const std::vector<msensor::IMUData> &imu_samples,
               const Eigen::Affine3d &pose, PointCloud &out);

  /// @param imu_samples the window's samples (ImuScanSynchronizer::Window::
  ///        samples; the split sample is not given to the deskew).
  /// @param motion used with `deskew_translation` only: the gyro bias and the
  ///        velocity at the scan end in the sensor frame (already limited to
  ///        kMaxDeskewSpeed by the caller). Not translating: rotation only.
  /// @param out replaced, capacity reused.
  /// @return true if the points were deskewed.
  bool process(const Scan &scan,
               const std::vector<msensor::IMUData> &imu_samples,
               const Eigen::Affine3d &pose, const DeskewMotion &motion,
               PointCloud &out);

  /// True if process() takes the translation path.
  bool translatesScans() const {
    return parameters_.deskew && parameters_.deskew_translation &&
           parameters_.points_per_second > 0;
  }

private:
  // The two ways to deskew, as in Preprocessor. Both leave their result in
  // deskewed_ and return true if the points were deskewed; without IMU samples
  // the translating one keeps the selected points and the rotating one nothing.
  bool deskewTranslating(const Scan &scan,
                         const std::vector<msensor::IMUData> &imu_samples,
                         const DeskewMotion &motion);
  bool deskewRotating(const Scan &scan,
                      const std::vector<msensor::IMUData> &imu_samples);
  /// The range and intensity filters; @p min_distance < 0: no minimum.
  void filter(const PointCloud &in, float min_distance, PointCloud &out) const;

  DenseCloudParameters parameters_;
  PointCloud deskewed_;
  std::vector<std::uint32_t> selected_;
};

} // namespace mslam
