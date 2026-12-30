#include "mslam/slam/dense/DenseCloudBuilder.hh"

#include "mslam/slam/ScanTiming.hh"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace mslam {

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
