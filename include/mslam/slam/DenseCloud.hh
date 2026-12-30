#pragma once

#include "mslam/common/Points.hh"
#include "mslam/config/Configuration.hh"
#include "mslam/map/Voxel.hh"
#include "mslam/slam/Deskew.hh"
#include "mslam/slam/ImuExtrinsic.hh"
#include "mslam/slam/ImuScanSync.hh"
#include "mslam/slam/Trajectory.hh"

#include "msensor/interface/IImu.hh"

#include <Eigen/Geometry>
#include <spdlog/logger.h>
#include <tsl/robin_set.h>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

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

/// Keeps the first point of each voxel over everything given to apply(), in
/// the order given. Memory is bounded by the occupied voxels. A point whose
/// voxel index does not fit an int (or is not finite) is dropped.
class GlobalVoxelFilter {
public:
  /// \throws std::invalid_argument if @p voxel_size is not finite and > 0.
  explicit GlobalVoxelFilter(float voxel_size);

  /// Removes from @p cloud the points whose voxel was seen before (in place,
  /// order kept).
  void apply(PointCloud &cloud);
  /// The same for points with a colour each: @p colors keeps those of the
  /// points kept.
  void apply(PointCloud &cloud, std::vector<Rgb> &colors);

  std::size_t occupiedVoxels() const { return occupied_.size(); }

private:
  /// True for the first point of its voxel.
  bool isFirst(const Point &point);

  float inverse_voxel_size_;
  tsl::robin_set<Voxel3> occupied_;
};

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

/// The motion of the sensor at the end of the scan of trajectory row @p row,
/// from the trajectory alone: the chord to the previous row,
/// `velocity_end_body = R_k^T (p_k - p_{k-1}) / (t_k - t_{k-1})`. It is the
/// translation linearly interpolated between the two scan-end poses: exact for
/// a constant velocity, off by at most a T^2 / 8 for an acceleration a over a
/// scan period T. The gyro bias is zero (a trajectory carries none) and
/// `translate` is true. nullopt (rotation only for that scan) when there is no
/// previous row or it is not the immediately preceding scan: `t_k - t_{k-1}`
/// must be positive and at most 1.5 times @p scan_period_ns. The speed is not
/// limited here.
std::optional<DeskewMotion> chordMotion(const Trajectory &trajectory,
                                        std::size_t row, double scan_period_ns);

/// What a run did.
struct DenseCloudStats {
  std::size_t scans = 0;           ///< scans in the recording
  std::size_t scans_with_pose = 0; ///< ... non-empty ones with a trajectory row
  std::size_t scans_used = 0;      ///< ... after `every`
  std::size_t scans_deskewed = 0;  ///< used scans that had an IMU window
  /// Scans matched to a row (`scans_with_pose` is their sum): the row's stamp
  /// is exactly the scan's, or within max_time_diff_ns of it (TUM only).
  std::size_t matched_exact = 0;
  std::size_t matched_near = 0;
  // Translation deskew only (as Preprocessor::Stats):
  std::size_t scans_translated = 0;    ///< deskewed with their translation
  std::size_t scans_rotation_only = 0; ///< no predecessor row, or a gap
  std::size_t velocity_clamps = 0;     ///< speed limited to kMaxDeskewSpeed
  std::size_t points_read = 0;         ///< points of the used scans
  std::size_t points_kept = 0;         ///< points handed to the sink
};

/// Receives the points of each used scan, in the map frame.
using DenseCloudSink = std::function<void(const PointCloud &)>;

/**
 * @brief Replays a recording against a trajectory into dense clouds, without
 * running SLAM.
 *
 * Feed the recording's IMU samples and scans in file order, then finish().
 * The scans are paired with the IMU samples exactly as bench_slam and the
 * live loop do: every non-empty scan goes through the ImuScanSynchronizer
 * (also the ones without a pose, so the windows of the others are the
 * pipeline's), held until the IMU covers it or the recording ends.
 *
 * A scan is matched to a row by its key: the header stamp for a
 * TrajectoryStamp::ScanStart trajectory (exactly), the scan end
 * `scanEndTimestamp()` for a ScanEnd one: exactly, else
 * the nearest unused row within `max_time_diff_ns`. A ScanEnd row serves one
 * scan only. With `deskew_translation` the velocity of each scan is
 * chordMotion() of its row. Never emits a miss, see DenseScanProcessor.
 */
class DenseCloudBuilder {
public:
  /// \throws std::invalid_argument if `every` is 0, or the trajectory is
  ///         ScanEnd-stamped and `points_per_second` is 0 (the scan end is not
  ///         known).
  DenseCloudBuilder(const DenseCloudParameters &parameters,
                    const Trajectory &trajectory, DenseCloudSink sink,
                    std::shared_ptr<spdlog::logger> logger);

  void pushImu(const msensor::IMUData &imu);
  void pushScan(Scan scan);
  /// End of the recording: processes the scans still waiting for the IMU.
  void finish();

  const DenseCloudStats &stats() const { return stats_; }
  const ImuSyncStats &syncStats() const { return sync_.stats(); }
  /// For the sink: the middle of the scan it is being given, between the first
  /// point and the last one (the header stamp without `points_per_second`).
  std::uint64_t scanMiddle() const;
  /// Trajectory rows that matched no scan (final after finish()).
  std::size_t unmatchedRows() const;

private:
  void drain(bool flush);
  void processFront();
  /// Fills cloud_ with the points of @p scan at the pose of row @p row and
  /// counts the deskew.
  void buildCloud(const Scan &scan, std::size_t row);
  /// The row of @p scan, and whether the match was exact.
  std::optional<std::pair<std::size_t, bool>> matchRow(const Scan &scan) const;

  DenseCloudParameters parameters_;
  const Trajectory &trajectory_;
  DenseCloudSink sink_;
  std::optional<ImuToLidar> imu_to_lidar_;
  ImuScanSynchronizer sync_;
  ImuScanSynchronizer::Window window_;
  DenseScanProcessor processor_;
  std::optional<GlobalVoxelFilter> voxel_filter_;
  std::deque<Scan> pending_;
  std::vector<char> row_matched_;
  PointCloud cloud_;
  DenseCloudStats stats_;
};

} // namespace mslam
