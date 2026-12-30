#include "mslam/slam/DenseCloud.hh"
#include "mslam/slam/ScanTiming.hh"

#include "mslam/slam/Deskew.hh"
#include "mslam/slam/Transform.hh"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace mslam {

DenseCloudParameters
DenseCloudParameters::fromConfig(const SlamConfiguration &config) {
  DenseCloudParameters parameters;
  parameters.with_imu = config.with_imu;
  parameters.imu_extrinsic = config.imu_extrinsic;
  parameters.imu_acceleration_scale = config.imu_acceleration_scale;
  parameters.points_per_second = config.preprocessor.points_per_second;
  parameters.deskew = config.preprocessor.deskew;
  parameters.deskew_translation = config.preprocessor.deskew_translation;
  parameters.min_distance = config.preprocessor.min_distance_to_center;
  parameters.min_intensity = config.preprocessor.min_intensity;
  return parameters;
}

GlobalVoxelFilter::GlobalVoxelFilter(float voxel_size)
    : inverse_voxel_size_(1.0F / voxel_size) {
  if (!std::isfinite(voxel_size) || voxel_size <= 0.0F) {
    throw std::invalid_argument("Voxel size must be finite and positive");
  }
}

bool GlobalVoxelFilter::isFirst(const Point &point) {
  // floor(v) must fit an int for PointToVoxel() to be defined.
  constexpr float k_limit = 1.0e9F;
  const float x = point.x * inverse_voxel_size_;
  const float y = point.y * inverse_voxel_size_;
  const float z = point.z * inverse_voxel_size_;
  return std::fabs(x) < k_limit && std::fabs(y) < k_limit &&
         std::fabs(z) < k_limit && // also false for NaN
         occupied_.insert(PointToVoxel(point, inverse_voxel_size_)).second;
}

void GlobalVoxelFilter::apply(PointCloud &cloud) {
  std::size_t kept = 0;
  for (const auto &point : cloud) {
    if (isFirst(point)) {
      cloud[kept++] = point;
    }
  }
  cloud.resize(kept);
}

void GlobalVoxelFilter::apply(PointCloud &cloud, std::vector<Rgb> &colors) {
  std::size_t kept = 0;
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    if (isFirst(cloud[i])) {
      cloud[kept] = cloud[i];
      colors[kept] = colors[i];
      ++kept;
    }
  }
  cloud.resize(kept);
  colors.resize(kept);
}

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

std::optional<DeskewMotion> chordMotion(const Trajectory &trajectory,
                                        std::size_t row,
                                        double scan_period_ns) {
  if (row == 0 || row >= trajectory.size()) {
    return std::nullopt;
  }
  const TrajectoryRow &current = trajectory.row(row);
  const TrajectoryRow &previous = trajectory.row(row - 1);
  if (current.timestamp_ns <= previous.timestamp_ns) {
    return std::nullopt;
  }
  const double dt_ns =
      static_cast<double>(current.timestamp_ns - previous.timestamp_ns);
  // The previous row is the previous scan only if it is about one period away.
  if (!(dt_ns <= 1.5 * scan_period_ns)) {
    return std::nullopt;
  }
  const Eigen::Affine3d pose = current.pose();
  const Eigen::Matrix3d R = pose.linear();
  const Eigen::Vector3d step =
      pose.translation() - previous.pose().translation();
  DeskewMotion motion;
  motion.velocity_end_body = R.transpose() * step / (dt_ns * 1e-9);
  motion.translate = true;
  if (!motion.velocity_end_body.allFinite()) {
    return std::nullopt;
  }
  return motion;
}

DenseCloudBuilder::DenseCloudBuilder(const DenseCloudParameters &parameters,
                                     const Trajectory &trajectory,
                                     DenseCloudSink sink,
                                     std::shared_ptr<spdlog::logger> logger)
    : parameters_(parameters), trajectory_(trajectory), sink_(std::move(sink)),
      imu_to_lidar_(makeImuToLidar(parameters.imu_extrinsic,
                                   parameters.imu_acceleration_scale)),
      sync_(parameters.with_imu, parameters.points_per_second,
            std::move(logger)),
      processor_(parameters), row_matched_(trajectory.size(), 0) {
  if (parameters_.every == 0) {
    throw std::invalid_argument("every must be at least 1");
  }
  if (trajectory_.stamp() == TrajectoryStamp::ScanEnd &&
      parameters_.points_per_second == 0) {
    throw std::invalid_argument(
        "a trajectory stamped at the scan end (TUM) needs "
        "preprocessor.points_per_second > 0 in the config: without it the end "
        "of a scan is not known");
  }
  if (parameters_.voxel_size > 0.0F) {
    voxel_filter_.emplace(parameters_.voxel_size);
  }
}

void DenseCloudBuilder::pushImu(const msensor::IMUData &imu) {
  sync_.push(imu_to_lidar_ ? imu_to_lidar_->convert(imu) : imu);
  drain(false);
}

void DenseCloudBuilder::pushScan(Scan scan) {
  ++stats_.scans;
  if (scan.points.empty()) {
    return; // bench_slam and the pipeline's callers skip empty scans
  }
  pending_.push_back(std::move(scan));
  drain(false);
}

void DenseCloudBuilder::finish() { drain(true); }

std::uint64_t DenseCloudBuilder::scanMiddle() const {
  const Scan &scan = pending_.front();
  const std::uint64_t start = scan.header.timestamp;
  return start + (scanEndTimestamp(scan, parameters_.points_per_second)
                      .value_or(start) -
                  start) /
                     2;
}

std::size_t DenseCloudBuilder::unmatchedRows() const {
  return static_cast<std::size_t>(
      std::count(row_matched_.begin(), row_matched_.end(), char{0}));
}

void DenseCloudBuilder::drain(bool flush) {
  while (!pending_.empty() && (flush || sync_.covers(pending_.front()))) {
    processFront();
    pending_.pop_front();
  }
}

std::optional<std::pair<std::size_t, bool>>
DenseCloudBuilder::matchRow(const Scan &scan) const {
  if (trajectory_.stamp() == TrajectoryStamp::ScanStart) {
    if (const auto row = trajectory_.find(scan.header.timestamp)) {
      return std::pair{*row, true};
    }
    return std::nullopt;
  }
  const auto end = scanEndTimestamp(scan, parameters_.points_per_second);
  if (!end.has_value()) {
    return std::nullopt; // excluded by the constructor
  }
  if (const auto row = trajectory_.find(*end);
      row.has_value() && row_matched_[*row] == 0) {
    return std::pair{*row, true};
  }
  if (const auto row = trajectory_.findNearest(
          *end, parameters_.max_time_diff_ns, row_matched_)) {
    return std::pair{*row, false};
  }
  return std::nullopt;
}

void DenseCloudBuilder::processFront() {
  const Scan &scan = pending_.front();
  // The window is taken for every scan, as the pipeline does, so that each
  // scan gets the samples the pipeline gave it.
  sync_.take(scan, window_);

  const auto match = matchRow(scan);
  if (!match.has_value()) {
    return;
  }
  const std::size_t row = match->first;
  row_matched_[row] = 1;
  ++stats_.scans_with_pose;
  ++(match->second ? stats_.matched_exact : stats_.matched_near);
  if ((stats_.scans_with_pose - 1) % parameters_.every != 0) {
    return;
  }

  ++stats_.scans_used;
  stats_.points_read += scan.points.size();
  buildCloud(scan, row);
  if (voxel_filter_) {
    voxel_filter_->apply(cloud_);
  }
  stats_.points_kept += cloud_.size();
  if (!cloud_.empty()) {
    sink_(cloud_);
  }
}

void DenseCloudBuilder::buildCloud(const Scan &scan, std::size_t row) {
  const Eigen::Affine3d pose = trajectory_.row(row).pose();
  if (!processor_.translatesScans()) {
    if (processor_.process(scan, window_.samples, pose, cloud_)) {
      ++stats_.scans_deskewed;
    }
    return;
  }
  // The velocity at the scan end from the trajectory; rotation only where the
  // previous row is not the previous scan.
  const double period_ns = static_cast<double>(scan.points.size()) * 1e9 /
                           static_cast<double>(parameters_.points_per_second);
  DeskewMotion motion =
      chordMotion(trajectory_, row, period_ns).value_or(DeskewMotion{});
  if (limitDeskewSpeed(motion)) {
    ++stats_.velocity_clamps;
  }
  if (processor_.process(scan, window_.samples, pose, motion, cloud_)) {
    ++stats_.scans_deskewed;
    ++(motion.translate ? stats_.scans_translated : stats_.scans_rotation_only);
  }
}

} // namespace mslam
