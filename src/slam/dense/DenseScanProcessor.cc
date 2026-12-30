#include "mslam/slam/dense/DenseScanProcessor.hh"

#include "mslam/slam/Transform.hh"

namespace mslam {

bool DenseScanProcessor::process(
    const Scan &scan, const std::vector<msensor::IMUData> &imu_samples,
    const Eigen::Affine3d &pose, PointCloud &out) {
  return process(scan, imu_samples, pose, DeskewMotion{}, out);
}

bool DenseScanProcessor::process(
    const Scan &scan, const std::vector<msensor::IMUData> &imu_samples,
    const Eigen::Affine3d &pose, const DeskewMotion &motion, PointCloud &out) {
  const PointCloud *source = &scan.points;
  float min_distance = parameters_.min_distance;
  bool deskewed = false;
  if (translatesScans()) {
    deskewed = deskewTranslating(scan, imu_samples, motion);
    source = &deskewed_;
    min_distance = -1.0F; // done already, on the raw points
  } else if (deskewRotating(scan, imu_samples)) {
    source = &deskewed_;
    deskewed = true;
  }
  filter(*source, min_distance, out);
  transformCloud(pose, out);
  return deskewed;
}

// As Preprocessor::process() with the translation on.
bool DenseScanProcessor::deskewTranslating(
    const Scan &scan, const std::vector<msensor::IMUData> &imu_samples,
    const DeskewMotion &motion) {
  selectRawPoints(scan.points, parameters_.min_distance, selected_);
  if (deskewSelected(scan, selected_, imu_samples,
                     parameters_.points_per_second, motion, deskewed_)) {
    return true;
  }
  deskewed_.clear();
  deskewed_.reserve(selected_.size());
  for (const std::uint32_t index : selected_) {
    deskewed_.push_back(scan.points[index]);
  }
  return false;
}

// Same condition and same call as Preprocessor::process().
bool DenseScanProcessor::deskewRotating(
    const Scan &scan, const std::vector<msensor::IMUData> &imu_samples) {
  if (!(parameters_.deskew && parameters_.points_per_second > 0)) {
    return false;
  }
  const double delta_t =
      1.0 / static_cast<double>(parameters_.points_per_second);
  return deskewInto(scan, imu_samples, delta_t, nullptr, deskewed_);
}

void DenseScanProcessor::filter(const PointCloud &in, float min_distance,
                                PointCloud &out) const {
  // The comparisons of VoxelFilter::apply() and removePointsNearCenter();
  // negated so that NaN fails them.
  const bool min_range_test = min_distance >= 0.0F;
  const float min_distance_squared = min_distance * min_distance;
  const bool max_range_test = parameters_.max_distance > 0.0F;
  const float max_distance_squared =
      parameters_.max_distance * parameters_.max_distance;
  const bool intensity_test = parameters_.min_intensity > 0.0F;

  out.clear();
  out.reserve(in.size());
  for (const auto &point : in) {
    // A miss: the driver writes (0, 0, 0) for a beam without a return. It would
    // draw a line from the sensor along the trajectory, so it is never kept,
    // whatever the minimum distance.
    if (isMiss(point)) {
      continue;
    }
    if (min_range_test || max_range_test) {
      const float squared = squaredRange(point);
      if (min_range_test && !(squared >= min_distance_squared)) {
        continue;
      }
      if (max_range_test && !(squared <= max_distance_squared)) {
        continue;
      }
    }
    if (intensity_test && !(point.intensity >= parameters_.min_intensity)) {
      continue;
    }
    out.push_back(point);
  }
}

} // namespace mslam
