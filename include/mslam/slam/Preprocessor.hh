#pragma once

#include "msensor/interface/IImu.hh"
#include "mslam/common/Points.hh"
#include "mslam/config/Configuration.hh"
#include "mslam/map/Voxel.hh"
#include "mslam/slam/Deskew.hh"

#include <Eigen/Dense>
#include <chrono>
#include <cstdint>
#include <memory>
#include <spdlog/spdlog.h>
#include <tsl/robin_map.h>
#include <tsl/robin_set.h>
#include <vector>

namespace mslam {

std::shared_ptr<Scan> removePointsNearCenter(const Scan &input,
                                             float min_distance);

/// Range filter, voxel downsample and intensity filter fused in one pass.
///
/// Equivalent to removePointsNearCenter(), a voxel downsample and an intensity
/// filter run in sequence, without the intermediate clouds
/// (test_preprocessor.cc holds that sequence as its reference). VoxelHash keeps
/// the first point of every voxel and VoxelGrid the voxel centroids, both in
/// the order the voxels are first seen. The voxel tables are kept between
/// calls, so a long-lived instance does not allocate in steady state.
class VoxelFilter {
public:
  /// @param min_distance Points closer than this to the origin are dropped; a
  ///        negative value disables the range test.
  /// @param min_intensity Representatives below this are dropped; a value <= 0
  ///        disables the test. Applied to the voxel representative only, as in
  ///        the sequential pipeline.
  /// @param out Replaced by the result; its capacity is reused. Must not alias
  ///        @p in.
  /// \throws std::invalid_argument if voxel_size is not finite and positive.
  void apply(const PointCloud &in, float min_distance, float voxel_size,
             DownsampleFilter filter, float min_intensity, PointCloud &out);

private:
  struct PointAccumulator {
    double x = 0.0, y = 0.0, z = 0.0, intensity = 0.0;
    std::size_t count = 0;
  };
  /// The range and intensity tests and the voxel size of one apply().
  struct Gates;

  /// DownsampleFilter::VoxelHash: keeps the first point of every voxel.
  void keepFirstPoints(const PointCloud &in, const Gates &gates,
                       PointCloud &out);
  /// DownsampleFilter::VoxelGrid: the centroid of every voxel.
  void voxelCentroids(const PointCloud &in, const Gates &gates,
                      PointCloud &out);

  tsl::robin_set<Voxel3> occupied_voxels_;
  tsl::robin_map<Voxel3, std::uint32_t> voxel_slots_;
  std::vector<PointAccumulator> accumulators_;
};

/// Encapsulates the full preprocessing pipeline configured once at
/// construction. Avoids re-reading config fields on every scan iteration and
/// keeps its working buffers between scans, so a scan costs no allocation once
/// the buffers have grown to the largest scan seen.
class Preprocessor {
public:
  Preprocessor(const PreprocessorParameters &config,
               std::shared_ptr<spdlog::logger> logger);

  /// Range filter only — used during map initialisation.
  std::shared_ptr<Scan> filterNearCenter(const Scan &scan) const;

  /// Full pipeline: optional IMU deskew, then range filter, voxel downsample
  /// and intensity filter fused in one pass over the points. The IMU samples
  /// are filtered to the scan window inside deskewInto(). The result goes to
  /// @p out (header copied, points replaced, capacity reused).
  ///
  /// With `deskew_translation` on (and `deskew`, `points_per_second`) the order
  /// is different, see the overload below; this one then deskews with no gyro
  /// bias and no velocity, i.e. rotation only.
  void process(const Scan &scan,
               const std::vector<msensor::IMUData> &imu_samples, Scan &out);

  /// Convenience overload allocating the result.
  std::shared_ptr<Scan>
  process(const Scan &scan, const std::vector<msensor::IMUData> &imu_samples);

  /// The pipeline with the motion of the sensor over the scan. With
  /// `deskew_translation` off @p motion is ignored and this is the overload
  /// above. With it on (needs `deskew` and `points_per_second` too):
  ///   1. selectRawPoints(): drop the misses (exact 0, 0, 0) and the points
  ///      closer than `min_distance_to_center`, on the RAW points;
  ///   2. deskewSelected() on the selection, with @p motion (its velocity
  ///      limited to kMaxDeskewSpeed, counted in Stats);
  ///   3. VoxelFilter with its range test off (the keep-first order and the
  ///      intensity test on the representative are unchanged).
  /// A scan with no IMU sample in its window goes through steps 1 and 3 with
  /// its points as they are.
  void process(const Scan &scan,
               const std::vector<msensor::IMUData> &imu_samples,
               const DeskewMotion &motion, Scan &out);

  /// True if process() takes the translation path (the three keys are on).
  bool translatesScans() const {
    return config_.deskew && config_.deskew_translation &&
           config_.points_per_second > 0;
  }

  /// Time spent in process() so far, by part (bench_slam prints it).
  struct Timings {
    std::chrono::nanoseconds deskew{0};
    std::chrono::nanoseconds filter{0};
  };
  const Timings &timings() const { return timings_; }

  /// Counters over the scans process() has seen.
  struct Stats {
    /// Scans that should have been deskewed (`deskew` on, `points_per_second`
    /// set) but found no IMU sample in their window, so they were used as they
    /// are.
    std::size_t scans_deskew_without_imu = 0;

    // The translation path only (translatesScans()):
    /// Scans deskewed with their translation.
    std::size_t scans_translated = 0;
    /// Scans deskewed by rotation only because the motion said the velocity
    /// was not valid (`translate` false): right after the seed scans or a
    /// reset, after a LiDAR-only scan, with the IMU off.
    std::size_t scans_rotation_only = 0;
    /// Scans whose velocity was above kMaxDeskewSpeed and was limited.
    std::size_t velocity_clamps = 0;
    /// Points that passed the raw selection, and of those the points that went
    /// through deskewSelected() (the scans without an IMU sample are in the
    /// first count only).
    std::size_t points_selected = 0;
    std::size_t points_deskewed = 0;
  };
  const Stats &stats() const { return stats_; }

private:
  Timings timings_;
  Stats stats_;
  PreprocessorParameters config_;
  std::shared_ptr<spdlog::logger> logger_;

  void countScanWithoutImu();
  /// process() with the translation on: select, deskew, then filter.
  void processTranslating(const Scan &scan,
                          const std::vector<msensor::IMUData> &imu_samples,
                          const DeskewMotion &motion, Scan &out);
  /// process() otherwise: deskew the rotation if it is on, then filter.
  void processRotationOnly(const Scan &scan,
                           const std::vector<msensor::IMUData> &imu_samples,
                           Scan &out);
  /// The first step of processTranslating() after the selection: deskewed_
  /// receives the points of selected_, moved by @p motion if the window has an
  /// IMU sample and as they are otherwise.
  void deskewSelection(const Scan &scan,
                       const std::vector<msensor::IMUData> &imu_samples,
                       const DeskewMotion &motion);
  /// The voxel filter over @p source into @p out, timed.
  void filterInto(const PointCloud &source, float min_distance,
                  const Scan &scan, Scan &out);

  // Working buffers reused across scans.
  PointCloud deskewed_;
  std::vector<std::uint32_t> selected_;
  VoxelFilter voxel_filter_;
};

} // namespace mslam
