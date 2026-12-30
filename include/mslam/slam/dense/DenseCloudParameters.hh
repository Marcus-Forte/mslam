#pragma once

#include "mslam/config/Configuration.hh"
#include "mslam/slam/ImuExtrinsic.hh"
#include "mslam/slam/Trajectory.hh"

#include <cstdint>
#include <optional>

namespace mslam {

/// What the dense cloud takes from the SLAM configuration and the command
/// line.
struct DenseCloudParameters {
  // The IMU pairing and the deskew: as in SlamPipeline / Preprocessor.
  bool with_imu = false;
  unsigned int points_per_second = 0;
  bool deskew = false;
  /// Remove the translation of the sensor over the scan too, as
  /// `preprocessor.deskew_translation` does online (needs `deskew` and
  /// `points_per_second`; otherwise it has no effect). The velocity comes from
  /// the trajectory, see DenseCloudBuilder. Struct default false;
  /// fromConfig() takes the config's value, which for a config file is on
  /// unless the key says false, whenever deskew, imu and points_per_second
  /// allow it.
  bool deskew_translation = false;
  /// A TUM row matches a scan whose end it misses by up to this much
  /// (nanoseconds; an exact match is preferred).
  std::uint64_t max_time_diff_ns = 1'000'000;

  /// Points closer than this to the sensor are dropped (squared distance
  /// `>= min_distance^2` is kept), as VoxelFilter does: the test runs for
  /// `min_distance >= 0` (a negative value disables it), so a NaN point is
  /// dropped even at 0.
  float min_distance = 0.0F;
  /// Points farther than this (squared distance `<= max_distance^2` is kept)
  /// are dropped; <= 0 disables it.
  float max_distance = 0.0F;
  /// Points with intensity below this are dropped (`>=` is kept); <= 0
  /// disables it. Applied to every point, not to a voxel representative.
  float min_intensity = 0.0F;
  /// Keep the first point of each voxel of this size over the whole cloud
  /// (the map frame); 0 keeps every point.
  float voxel_size = 0.0F;
  /// Use every n-th scan that has a pose, starting with the first.
  unsigned int every = 1;
  /// The config's `imu_extrinsic`: set, every IMU sample is converted to the
  /// LiDAR frame as SlamPipeline::pushImu() does (ImuToLidar; the deskew only
  /// reads the gyro, so only the rotation changes the cloud).
  std::optional<ImuExtrinsic> imu_extrinsic;
  /// `imu_acceleration_scale`, for ImuToLidar's units.
  double imu_acceleration_scale = 1.0;

  /// With_imu, imu_extrinsic, imu_acceleration_scale, deskew,
  /// deskew_translation, points_per_second, min_distance_to_center and
  /// min_intensity of @p config; the rest at its default.
  static DenseCloudParameters fromConfig(const SlamConfiguration &config);

  /// The deskew mode these parameters build the cloud in, as
  /// tumHeaderLines() names them. Deskewing needs `deskew`, `with_imu` and
  /// `points_per_second > 0` (DenseScanProcessor deskews nothing without it).
  DeskewMode deskewMode() const {
    return deskewModeFor(deskew && with_imu && points_per_second > 0,
                         deskew_translation);
  }
};

} // namespace mslam
