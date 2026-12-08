#include "mslam/slam/Preprocessor.hh"
#include "mslam/slam/Deskew.hh"

#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>

namespace mslam {

namespace {

float squaredDistanceToCenter(const Point &point) {
  return point.x * point.x + point.y * point.y + point.z * point.z;
}

} // namespace

void VoxelFilter::apply(const PointCloud &in, float min_distance,
                        float voxel_size, DownsampleFilter filter,
                        float min_intensity, PointCloud &out) {
  if (!std::isfinite(voxel_size) || voxel_size <= 0.0F) {
    throw std::invalid_argument("Voxel size must be finite and positive");
  }

  const bool range_test = min_distance >= 0.0F;
  const float min_distance_squared = min_distance * min_distance;
  const bool intensity_test = min_intensity > 0.0F;
  const float inverse_voxel_size = 1.0F / voxel_size;

  out.clear();

  if (filter == DownsampleFilter::VoxelHash) {
    occupied_voxels_.clear();
    for (const auto &point : in) {
      if (range_test &&
          !(squaredDistanceToCenter(point) >= min_distance_squared)) {
        continue;
      }
      // The first point of a voxel represents it, even if the intensity test
      // then rejects it.
      if (!occupied_voxels_.insert(PointToVoxel(point, inverse_voxel_size))
               .second) {
        continue;
      }
      if (intensity_test && !(point.intensity >= min_intensity)) {
        continue;
      }
      out.push_back(point);
    }
    return;
  }

  voxel_slots_.clear();
  accumulators_.clear();
  for (const auto &point : in) {
    if (range_test &&
        !(squaredDistanceToCenter(point) >= min_distance_squared)) {
      continue;
    }
    const auto [it, inserted] = voxel_slots_.try_emplace(
        PointToVoxel(point, inverse_voxel_size),
        static_cast<std::uint32_t>(accumulators_.size()));
    if (inserted) {
      accumulators_.emplace_back();
    }
    auto &accumulator = accumulators_[it->second];
    accumulator.x += point.x;
    accumulator.y += point.y;
    accumulator.z += point.z;
    accumulator.intensity += point.intensity;
    ++accumulator.count;
  }

  out.reserve(accumulators_.size());
  for (const auto &accumulator : accumulators_) {
    const auto count = static_cast<double>(accumulator.count);
    Point centroid;
    centroid.x = static_cast<float>(accumulator.x / count);
    centroid.y = static_cast<float>(accumulator.y / count);
    centroid.z = static_cast<float>(accumulator.z / count);
    centroid.intensity = static_cast<float>(accumulator.intensity / count);
    if (intensity_test && !(centroid.intensity >= min_intensity)) {
      continue;
    }
    out.push_back(centroid);
  }
}

std::shared_ptr<Scan> downsample(const Scan &input, float voxel_size,
                                 DownsampleFilter filter) {
  auto filtered_scan = std::make_shared<Scan>();
  filtered_scan->header = input.header;
  VoxelFilter{}.apply(input.points, /*min_distance=*/-1.0F, voxel_size, filter,
                      /*min_intensity=*/0.0F, filtered_scan->points);
  return filtered_scan;
}

std::shared_ptr<Scan> removePointsNearCenter(const Scan &input,
                                             float min_distance) {
  auto filtered_scan = std::make_shared<Scan>();
  filtered_scan->header = input.header;

  const float min_distance_squared = min_distance * min_distance;
  filtered_scan->points.reserve(input.points.size());

  for (const auto &point : input.points) {
    if (squaredDistanceToCenter(point) >= min_distance_squared) {
      filtered_scan->points.push_back(point);
    }
  }

  return filtered_scan;
}

std::shared_ptr<Scan> filterByIntensity(const Scan &input,
                                        float min_intensity) {
  if (min_intensity <= 0.0F) {
    return std::make_shared<Scan>(input); // filter disabled: plain copy
  }
  auto filtered_scan = std::make_shared<Scan>();
  filtered_scan->header = input.header;

  filtered_scan->points.reserve(input.points.size());

  for (const auto &point : input.points) {
    if (point.intensity >= min_intensity) {
      filtered_scan->points.push_back(point);
    }
  }

  return filtered_scan;
}

Preprocessor::Preprocessor(const PreProcessor &config,
                           std::shared_ptr<spdlog::logger> logger)
    : config_(config), logger_(std::move(logger)) {}

std::shared_ptr<Scan> Preprocessor::filterNearCenter(const Scan &scan) const {
  return removePointsNearCenter(scan, config_.min_distance_to_center);
}

void Preprocessor::countScanWithoutImu() {
  // One line for the first, a count for the rest (Stats): a recording or a
  // sensor without IMU would otherwise log on every scan.
  if (++stats_.scans_deskew_without_imu == 1 && logger_) {
    logger_->warn("Deskew: no IMU sample inside the lidar range of a scan, "
                  "using it undistorted (counted, not logged again)");
  }
}

void Preprocessor::process(const Scan &scan,
                           const std::vector<msensor::IMUData> &imu_samples,
                           Scan &out) {
  process(scan, imu_samples, DeskewMotion{}, out);
}

void Preprocessor::process(const Scan &scan,
                           const std::vector<msensor::IMUData> &imu_samples,
                           const DeskewMotion &motion, Scan &out) {
  if (translatesScans()) {
    const auto deskew_start = std::chrono::steady_clock::now();
    // The range and miss test on the raw points, then the deskew on what is
    // left (a translated miss would be a ghost point, and the range of a
    // translated point is not the sensor's).
    selectRawPoints(scan.points, config_.min_distance_to_center, selected_);
    stats_.points_selected += selected_.size();

    DeskewMotion limited = motion;
    if (limitDeskewSpeed(limited)) {
      ++stats_.velocity_clamps;
    }
    if (deskewSelected(scan, selected_, imu_samples, config_.points_per_second,
                       limited, deskewed_)) {
      stats_.points_deskewed += selected_.size();
      ++(limited.translate ? stats_.scans_translated
                           : stats_.scans_rotation_only);
    } else {
      countScanWithoutImu();
      deskewed_.clear();
      deskewed_.reserve(selected_.size());
      for (const std::uint32_t index : selected_) {
        deskewed_.push_back(scan.points[index]);
      }
    }

    const auto filter_start = std::chrono::steady_clock::now();
    timings_.deskew += filter_start - deskew_start;
    out.header = scan.header;
    voxel_filter_.apply(deskewed_, /*min_distance=*/-1.0F, config_.voxel_size,
                        config_.downsample_filter, config_.min_intensity,
                        out.points);
    timings_.filter += std::chrono::steady_clock::now() - filter_start;
    return;
  }

  const auto deskew_start = std::chrono::steady_clock::now();
  const PointCloud *source = &scan.points;
  if (config_.deskew && config_.points_per_second > 0) {
    const double delta_t = 1.0 / static_cast<double>(config_.points_per_second);
    if (deskewInto(scan, imu_samples, delta_t, logger_, deskewed_)) {
      source = &deskewed_;
    } else {
      countScanWithoutImu();
    }
  }

  const auto filter_start = std::chrono::steady_clock::now();
  timings_.deskew += filter_start - deskew_start;
  out.header = scan.header;
  voxel_filter_.apply(*source, config_.min_distance_to_center,
                      config_.voxel_size, config_.downsample_filter,
                      config_.min_intensity, out.points);
  timings_.filter += std::chrono::steady_clock::now() - filter_start;
}

std::shared_ptr<Scan>
Preprocessor::process(const Scan &scan,
                      const std::vector<msensor::IMUData> &imu_samples) {
  auto result = std::make_shared<Scan>();
  process(scan, imu_samples, *result);
  return result;
}

} // namespace mslam
