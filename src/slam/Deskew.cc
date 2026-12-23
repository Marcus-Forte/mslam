#include "mslam/slam/Deskew.hh"
#include "mslam/slam/DeskewMath.hh"
#include "mslam/slam/ScanTiming.hh"

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <spdlog/spdlog.h>
#include <stdexcept>

namespace mslam {

namespace {

constexpr double kNanosecondsPerSecond = 1e9;
constexpr double kSecondsPerNanosecond = 1e-9;
// Absorbs double rounding when comparing nanosecond timestamps (~1e9).
constexpr double kTimestampToleranceNs = 1e-3;

Eigen::Vector3d angularVelocityOf(const msensor::IMUData &sample) {
  return {sample.gx, sample.gy, sample.gz};
}

using deskew_detail::rotationIncrement;
using deskew_detail::RotationIncrementMemo;

// --- deskewInto(): times in double epoch nanoseconds -----------------------

// The samples that fall inside the scan window, sorted, so the caller can hand
// over any IMU batch and the input order does not matter.
std::vector<msensor::IMUData>
samplesInWindow(const std::vector<msensor::IMUData> &imu_samples,
                double start_time_ns, double end_time_ns) {
  std::vector<msensor::IMUData> samples;
  samples.reserve(imu_samples.size());
  for (const auto &sample : imu_samples) {
    const double sample_time_ns = static_cast<double>(sample.header.timestamp);
    if (sample_time_ns + kTimestampToleranceNs >= start_time_ns &&
        sample_time_ns - kTimestampToleranceNs <= end_time_ns) {
      samples.push_back(sample);
    }
  }
  std::sort(samples.begin(), samples.end(),
            [](const msensor::IMUData &lhs, const msensor::IMUData &rhs) {
              return lhs.header.timestamp < rhs.header.timestamp;
            });
  return samples;
}

// Rotation of the sensor over the whole scan, from the first to the last point
// (zero-order hold, one increment per IMU interval).
Eigen::Matrix3d scanRotation(const std::vector<msensor::IMUData> &samples,
                             double start_time_ns, double end_time_ns) {
  Eigen::Matrix3d total_rotation = Eigen::Matrix3d::Identity();
  double time_ns = start_time_ns;
  Eigen::Vector3d omega = angularVelocityOf(samples.front());
  for (std::size_t k = 1; k < samples.size(); ++k) {
    const double boundary_ns = static_cast<double>(samples[k].header.timestamp);
    total_rotation *= rotationIncrement(omega, (boundary_ns - time_ns) /
                                                   kNanosecondsPerSecond);
    time_ns = boundary_ns;
    omega = angularVelocityOf(samples[k]);
  }
  total_rotation *=
      rotationIncrement(omega, (end_time_ns - time_ns) / kNanosecondsPerSecond);
  return total_rotation;
}

// Rotates every point into the frame of the scan end. @p orientation starts as
// that of the first point relative to the end, R_end^T * R_0, and is built up
// over the point times; the angular velocity is held (zero-order hold) until
// the next sample is reached.
void rotateToScanEnd(const PointCloud &points,
                     const std::vector<msensor::IMUData> &samples,
                     double start_time_ns, double step_ns,
                     Eigen::Matrix3d orientation, PointCloud &out) {
  double previous_time_ns = start_time_ns;
  std::size_t sample_index = 0;
  Eigen::Vector3d angular_velocity = angularVelocityOf(samples.front());
  RotationIncrementMemo increments;

  for (std::size_t i = 0; i < points.size(); ++i) {
    const double point_time_ns =
        start_time_ns + static_cast<double>(i) * step_ns;

    while (sample_index + 1 < samples.size() &&
           static_cast<double>(samples[sample_index + 1].header.timestamp) <=
               point_time_ns) {
      const double boundary_ns =
          static_cast<double>(samples[sample_index + 1].header.timestamp);
      orientation *=
          increments.get(angular_velocity, (boundary_ns - previous_time_ns) /
                                               kNanosecondsPerSecond);
      previous_time_ns = boundary_ns;
      ++sample_index;
      angular_velocity = angularVelocityOf(samples[sample_index]);
      increments.reset();
    }

    orientation *=
        increments.get(angular_velocity, (point_time_ns - previous_time_ns) /
                                             kNanosecondsPerSecond);
    previous_time_ns = point_time_ns;

    const auto &point = points[i];
    const Eigen::Vector3d corrected =
        orientation * Eigen::Vector3d(point.x, point.y, point.z);

    out[i].x = static_cast<float>(corrected.x());
    out[i].y = static_cast<float>(corrected.y());
    out[i].z = static_cast<float>(corrected.z());
    out[i].intensity = point.intensity;
  }
}

// --- deskewSelected(): times in integer ns offsets from the first point ----

struct OffsetSample {
  std::int64_t offset_ns;
  Eigen::Vector3d omega; ///< gyro with the bias removed
};

double secondsOf(std::int64_t ns) {
  return static_cast<double>(ns) * kSecondsPerNanosecond;
}

// The samples of the scan window [0, end_ns], sorted. The difference of the
// stamps is taken in unsigned arithmetic and read as signed, so it is exact
// whatever the epoch.
std::vector<OffsetSample>
offsetSamples(std::span<const msensor::IMUData> imu_samples,
              std::uint64_t scan_start_ns, std::int64_t end_ns,
              const Eigen::Vector3d &gyro_bias) {
  std::vector<OffsetSample> samples;
  samples.reserve(imu_samples.size());
  for (const auto &sample : imu_samples) {
    const auto offset_ns =
        static_cast<std::int64_t>(sample.header.timestamp - scan_start_ns);
    if (offset_ns >= 0 && offset_ns <= end_ns) {
      samples.push_back({offset_ns, angularVelocityOf(sample) - gyro_bias});
    }
  }
  std::stable_sort(samples.begin(), samples.end(),
                   [](const OffsetSample &lhs, const OffsetSample &rhs) {
                     return lhs.offset_ns < rhs.offset_ns;
                   });
  return samples;
}

// As scanRotation(), over the offsets [0, end_ns].
Eigen::Matrix3d scanRotation(const std::vector<OffsetSample> &samples,
                             std::int64_t end_ns) {
  Eigen::Matrix3d total_rotation = Eigen::Matrix3d::Identity();
  std::int64_t time_ns = 0;
  Eigen::Vector3d omega = samples.front().omega;
  for (std::size_t k = 1; k < samples.size(); ++k) {
    total_rotation *=
        rotationIncrement(omega, secondsOf(samples[k].offset_ns - time_ns));
    time_ns = samples[k].offset_ns;
    omega = samples[k].omega;
  }
  total_rotation *= rotationIncrement(omega, secondsOf(end_ns - time_ns));
  return total_rotation;
}

// The sweep of deskewSelected(): the points @p indices of @p scan, rotated and
// (if the motion says so) translated into the frame of the scan end.
// @p orientation starts as R_end^T * R_0.
void deskewSweep(const Scan &scan, std::span<const std::uint32_t> indices,
                 const std::vector<OffsetSample> &samples,
                 unsigned int points_per_second, const DeskewMotion &motion,
                 Eigen::Matrix3d orientation, PointCloud &out) {
  const std::int64_t end_ns =
      pointOffsetNs(scan.points.size() - 1, points_per_second);
  std::int64_t previous_ns = 0;
  std::size_t sample_index = 0;
  Eigen::Vector3d angular_velocity = samples.front().omega;
  RotationIncrementMemo increments;
  const bool translate = motion.translate;
  // When the point period is a whole number of nanoseconds (200000 points per
  // second: 5000 ns) the offset is that multiple, which is exactly what
  // pointOffsetNs() rounds to; it saves a division and a rounding per point.
  const std::int64_t exact_step_ns =
      static_cast<std::int64_t>(kNanosecondsPerSecond) % points_per_second == 0
          ? static_cast<std::int64_t>(kNanosecondsPerSecond) / points_per_second
          : 0;

  for (std::size_t k = 0; k < indices.size(); ++k) {
    const std::size_t index = indices[k];
    const std::int64_t point_ns =
        exact_step_ns != 0 ? static_cast<std::int64_t>(index) * exact_step_ns
                           : pointOffsetNs(index, points_per_second);
    if (point_ns < previous_ns) {
      throw std::invalid_argument("deskew: indices must be ascending");
    }

    while (sample_index + 1 < samples.size() &&
           samples[sample_index + 1].offset_ns <= point_ns) {
      const std::int64_t boundary_ns = samples[sample_index + 1].offset_ns;
      orientation *= increments.get(angular_velocity,
                                    secondsOf(boundary_ns - previous_ns));
      previous_ns = boundary_ns;
      ++sample_index;
      angular_velocity = samples[sample_index].omega;
      increments.reset();
    }
    orientation *=
        increments.get(angular_velocity, secondsOf(point_ns - previous_ns));
    previous_ns = point_ns;

    const Point &point = scan.points[index];
    Point &result = out[k];
    result.intensity = point.intensity;
    if (isMiss(point)) {
      result.x = result.y = result.z = 0.0F; // a miss stays a miss
      continue;
    }
    Eigen::Vector3d corrected =
        orientation * Eigen::Vector3d(point.x, point.y, point.z);
    if (translate) {
      corrected -= motion.velocity_end_body * secondsOf(end_ns - point_ns);
    }
    result.x = static_cast<float>(corrected.x());
    result.y = static_cast<float>(corrected.y());
    result.z = static_cast<float>(corrected.z());
  }
}

} // namespace

bool deskewInto(const Scan &scan,
                const std::vector<msensor::IMUData> &imu_samples,
                double delta_t, const std::shared_ptr<spdlog::logger> &logger,
                PointCloud &out) {
  const auto start_time = std::chrono::steady_clock::now();
  const auto elapsed_ms = [&start_time] {
    return std::chrono::duration<double, std::milli>(
               std::chrono::steady_clock::now() - start_time)
        .count();
  };

  if (!std::isfinite(delta_t) || delta_t <= 0.0) {
    throw std::invalid_argument("deskew: delta_t must be finite and positive");
  }

  const std::size_t num_points = scan.points.size();
  if (num_points == 0) {
    out.clear();
    return true;
  }

  const double start_time_ns = static_cast<double>(scan.header.timestamp);
  const double step_ns = delta_t * kNanosecondsPerSecond;
  const double end_time_ns =
      start_time_ns + static_cast<double>(num_points - 1) * step_ns;

  const std::vector<msensor::IMUData> samples =
      samplesInWindow(imu_samples, start_time_ns, end_time_ns);

  // Once per scan: debug level. A scan without a sample is the caller's to
  // count (Preprocessor::Stats), not a line per scan here.
  const auto log_summary = [&] {
    if (logger) {
      logger->debug(
          "Deskew took {:.3f} ms; {} of {} IMU samples fit the lidar range",
          elapsed_ms(), samples.size(), imu_samples.size());
    }
  };

  if (samples.empty()) {
    log_summary();
    return false;
  }

  out.resize(num_points);
  // The inverse of the scan's rotation is the orientation the sweep starts
  // from, so that it ends on the identity: the points are expressed in the
  // sensor frame at the LAST point's time.
  const Eigen::Matrix3d total_rotation =
      scanRotation(samples, start_time_ns, end_time_ns);
  rotateToScanEnd(scan.points, samples, start_time_ns, step_ns,
                  total_rotation.transpose(), out);

  log_summary();
  return true;
}

bool limitDeskewSpeed(DeskewMotion &motion) {
  if (!motion.translate) {
    return false;
  }
  const double speed = motion.velocity_end_body.norm();
  if (!(speed > kMaxDeskewSpeed)) {
    return false;
  }
  motion.velocity_end_body *= kMaxDeskewSpeed / speed;
  return true;
}

void selectRawPoints(const PointCloud &points, float min_distance,
                     std::vector<std::uint32_t> &indices) {
  // Branch-free: about a quarter of the points of a scan are dropped in no
  // pattern, which a branch mispredicts. Write the index, advance on keep.
  indices.resize(points.size());
  std::uint32_t *out = indices.data();
  std::size_t kept = 0;
  const bool range_test = min_distance >= 0.0F;
  const float min_distance_squared = min_distance * min_distance;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const Point &point = points[i];
    const bool miss = isMiss(point);
    const float squared = squaredRange(point);
    const bool in_range = !range_test || squared >= min_distance_squared;
    out[kept] = static_cast<std::uint32_t>(i);
    kept += (!miss && in_range) ? 1U : 0U;
  }
  indices.resize(kept);
}

bool deskewSelected(const Scan &scan, std::span<const std::uint32_t> indices,
                    std::span<const msensor::IMUData> imu_samples,
                    unsigned int points_per_second, const DeskewMotion &motion,
                    PointCloud &out) {
  if (points_per_second == 0) {
    throw std::invalid_argument("deskew: points_per_second must be positive");
  }
  const std::size_t num_points = scan.points.size();
  if (num_points == 0) {
    out.clear();
    return true;
  }
  const std::int64_t end_ns = pointOffsetNs(num_points - 1, points_per_second);

  const std::vector<OffsetSample> samples = offsetSamples(
      imu_samples, scan.header.timestamp, end_ns, motion.gyro_bias);
  if (samples.empty()) {
    return false;
  }

  if (indices.empty()) {
    out.clear();
    return true;
  }
  if (indices.back() >= num_points) {
    throw std::out_of_range("deskew: point index past the end of the scan");
  }

  out.resize(indices.size());
  const Eigen::Matrix3d total_rotation = scanRotation(samples, end_ns);
  deskewSweep(scan, indices, samples, points_per_second, motion,
              total_rotation.transpose(), out);
  return true;
}

} // namespace mslam
