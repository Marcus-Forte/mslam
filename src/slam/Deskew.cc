#include "mslam/slam/Deskew.hh"
#include "mslam/slam/DeskewMath.hh"
#include "mslam/slam/SE3.hh"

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

} // namespace

std::shared_ptr<Scan> deskew(const Scan &scan,
                             const Eigen::Affine3d &relative_motion) {
  auto result = std::make_shared<Scan>();
  result->header = scan.header;
  const std::size_t num_points = scan.points.size();
  if (num_points == 0) {
    return result;
  }

  const auto omega = se3Log(relative_motion);

  result->points.resize(num_points);

  for (std::size_t i = 0; i < num_points; ++i) {
    const double stamp =
        static_cast<double>(i) / static_cast<double>(num_points - 1);
    const Eigen::Affine3d pose = se3Exp((stamp - 1.0) * omega);

    const auto &pt = scan.points[i];
    const Eigen::Vector3d p(pt.x, pt.y, pt.z);
    const Eigen::Vector3d p_corrected = pose * p;

    result->points[i].x = static_cast<float>(p_corrected.x());
    result->points[i].y = static_cast<float>(p_corrected.y());
    result->points[i].z = static_cast<float>(p_corrected.z());
    result->points[i].intensity = pt.intensity;
  }

  return result;
}

std::shared_ptr<Scan> deskew(const Scan &scan,
                             const Eigen::Affine3d &relative_motion,
                             unsigned int scan_rate, double delta_t) {
  auto result = std::make_shared<Scan>();
  result->header = scan.header;
  const std::size_t num_points = scan.points.size();
  if (num_points == 0) {
    return result;
  }

  const auto omega_ref = se3Log(relative_motion);

  // Scale twist: relative_motion was observed over delta_t seconds,
  // but this scan spans scan_duration seconds at the known scan_rate.
  const double scan_duration =
      static_cast<double>(num_points - 1) / static_cast<double>(scan_rate);
  const auto omega = omega_ref * (scan_duration / delta_t);

  result->points.resize(num_points);

  for (std::size_t i = 0; i < num_points; ++i) {
    const double stamp =
        static_cast<double>(i) / static_cast<double>(num_points - 1);
    const Eigen::Affine3d pose = se3Exp((stamp - 1.0) * omega);

    const auto &pt = scan.points[i];
    const Eigen::Vector3d p(pt.x, pt.y, pt.z);
    const Eigen::Vector3d p_corrected = pose * p;

    result->points[i].x = static_cast<float>(p_corrected.x());
    result->points[i].y = static_cast<float>(p_corrected.y());
    result->points[i].z = static_cast<float>(p_corrected.z());
    result->points[i].intensity = pt.intensity;
  }

  return result;
}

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

  // Keep only the samples that fall inside the scan window and sort them, so
  // the caller can hand over any IMU batch and the input order does not matter.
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

  // Rotation of the sensor over the whole scan, from the first to the last
  // point (zero-order hold, one increment per IMU interval). Its inverse is
  // the starting orientation below, so that the sweep ends on the identity:
  // the points are expressed in the sensor frame at the LAST point's time.
  Eigen::Matrix3d total_rotation = Eigen::Matrix3d::Identity();
  {
    double time_ns = start_time_ns;
    Eigen::Vector3d omega = angularVelocityOf(samples.front());
    for (std::size_t k = 1; k < samples.size(); ++k) {
      const double boundary_ns =
          static_cast<double>(samples[k].header.timestamp);
      total_rotation *= rotationIncrement(omega, (boundary_ns - time_ns) /
                                                     kNanosecondsPerSecond);
      time_ns = boundary_ns;
      omega = angularVelocityOf(samples[k]);
    }
    total_rotation *= rotationIncrement(omega, (end_time_ns - time_ns) /
                                                   kNanosecondsPerSecond);
  }

  // Orientation of the sensor relative to the scan END, built up as we sweep
  // the point times: R_end^T * R_i. The angular velocity is held (zero-order
  // hold) until the next sample is reached.
  Eigen::Matrix3d orientation = total_rotation.transpose();
  double previous_time_ns = start_time_ns;
  std::size_t sample_index = 0;
  Eigen::Vector3d angular_velocity = angularVelocityOf(samples.front());
  RotationIncrementMemo increments;

  for (std::size_t i = 0; i < num_points; ++i) {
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

    const auto &point = scan.points[i];
    const Eigen::Vector3d corrected =
        orientation * Eigen::Vector3d(point.x, point.y, point.z);

    out[i].x = static_cast<float>(corrected.x());
    out[i].y = static_cast<float>(corrected.y());
    out[i].z = static_cast<float>(corrected.z());
    out[i].intensity = point.intensity;
  }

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

std::int64_t pointOffsetNs(std::size_t index, unsigned int points_per_second) {
  // The expression of ImuScanSynchronizer::scanEndTimestamp(), so that the
  // scan end here is the t_end the IMU window was cut at.
  return std::llround(static_cast<double>(index) * kNanosecondsPerSecond /
                      static_cast<double>(points_per_second));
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
    const bool miss = point.x == 0.0F && point.y == 0.0F && point.z == 0.0F;
    const float squared =
        point.x * point.x + point.y * point.y + point.z * point.z;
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

  // The samples of the scan window, as (offset from the first point, gyro with
  // the bias removed), sorted. The difference is taken in unsigned arithmetic
  // and read as signed, so it is exact whatever the epoch.
  struct Sample {
    std::int64_t offset_ns;
    Eigen::Vector3d omega;
  };
  std::vector<Sample> samples;
  samples.reserve(imu_samples.size());
  for (const auto &sample : imu_samples) {
    const auto offset_ns = static_cast<std::int64_t>(sample.header.timestamp -
                                                     scan.header.timestamp);
    if (offset_ns >= 0 && offset_ns <= end_ns) {
      samples.push_back(
          {offset_ns, angularVelocityOf(sample) - motion.gyro_bias});
    }
  }
  if (samples.empty()) {
    return false;
  }
  std::stable_sort(samples.begin(), samples.end(),
                   [](const Sample &lhs, const Sample &rhs) {
                     return lhs.offset_ns < rhs.offset_ns;
                   });

  if (indices.empty()) {
    out.clear();
    return true;
  }
  if (indices.back() >= num_points) {
    throw std::out_of_range("deskew: point index past the end of the scan");
  }

  const auto seconds = [](std::int64_t ns) {
    return static_cast<double>(ns) * kSecondsPerNanosecond;
  };

  // Rotation over the whole scan, first to last point: its inverse is the
  // orientation the sweep starts from, so that the sweep ends on the identity.
  Eigen::Matrix3d total_rotation = Eigen::Matrix3d::Identity();
  {
    std::int64_t time_ns = 0;
    Eigen::Vector3d omega = samples.front().omega;
    for (std::size_t k = 1; k < samples.size(); ++k) {
      total_rotation *=
          rotationIncrement(omega, seconds(samples[k].offset_ns - time_ns));
      time_ns = samples[k].offset_ns;
      omega = samples[k].omega;
    }
    total_rotation *= rotationIncrement(omega, seconds(end_ns - time_ns));
  }

  out.resize(indices.size());
  Eigen::Matrix3d orientation = total_rotation.transpose(); // R_end^T R_0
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
      orientation *=
          increments.get(angular_velocity, seconds(boundary_ns - previous_ns));
      previous_ns = boundary_ns;
      ++sample_index;
      angular_velocity = samples[sample_index].omega;
      increments.reset();
    }
    orientation *=
        increments.get(angular_velocity, seconds(point_ns - previous_ns));
    previous_ns = point_ns;

    const Point &point = scan.points[index];
    Point &result = out[k];
    result.intensity = point.intensity;
    if (point.x == 0.0F && point.y == 0.0F && point.z == 0.0F) {
      result.x = result.y = result.z = 0.0F; // a miss stays a miss
      continue;
    }
    Eigen::Vector3d corrected =
        orientation * Eigen::Vector3d(point.x, point.y, point.z);
    if (translate) {
      corrected -= motion.velocity_end_body * seconds(end_ns - point_ns);
    }
    result.x = static_cast<float>(corrected.x());
    result.y = static_cast<float>(corrected.y());
    result.z = static_cast<float>(corrected.z());
  }
  return true;
}

std::shared_ptr<Scan> deskew(const Scan &scan,
                             const std::vector<msensor::IMUData> &imu_samples,
                             double delta_t,
                             std::shared_ptr<spdlog::logger> logger) {
  auto result = std::make_shared<Scan>();
  result->header = scan.header;
  if (!deskewInto(scan, imu_samples, delta_t, logger, result->points)) {
    result->points = scan.points;
  }
  return result;
}

} // namespace mslam
