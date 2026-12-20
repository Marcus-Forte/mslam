#pragma once

#include "mslam/common/Points.hh"
#include "mslam/config/IConfig.hh"
#include "mslam/map/Voxel.hh"
#include "mslam/slam/Deskew.hh"
#include "mslam/slam/ImuExtrinsic.hh"
#include "mslam/slam/ImuScanSync.hh"

#include "msensor/interface/IImu.hh"

#include <Eigen/Geometry>
#include <spdlog/logger.h>
#include <tsl/robin_set.h>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <functional>
#include <istream>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace mslam {

/// One pose of a trajectory file, in the map frame: the pose of the scan-end
/// frame of one scan. What `timestamp_ns` is the time of depends on the file
/// (Trajectory::stamp()).
struct TrajectoryRow {
  std::uint64_t timestamp_ns = 0;
  double x = 0.0, y = 0.0, z = 0.0;          ///< m
  double roll = 0.0, pitch = 0.0, yaw = 0.0; ///< rad, R = Rx * Ry * Rz
  /// Set by the TUM reader: the rotation exactly as the quaternion gave it. The
  /// Euler angles are then unused (and 0), so no angle singularity or rounding
  /// comes in.
  std::optional<Eigen::Matrix3d> rotation;

  /// The rotation matrix if set, otherwise `toAffine(x, y, z, roll, pitch,
  /// yaw)`.
  Eigen::Affine3d pose() const;
};

/// What a row's timestamp is the time of.
enum class TrajectoryStamp {
  ScanStart, ///< the scan's header (first point), as `bench_slam --trajectory`
  ScanEnd,   ///< the scan's last point, as the TUM file of `bench_slam --tum`
};

/// The rows of a trajectory file, one representation for both formats. Row
/// order is the file order.
class Trajectory {
public:
  /// Adds a row; returns false (and adds nothing) if a row with the same
  /// timestamp exists.
  bool add(const TrajectoryRow &row);

  std::size_t size() const { return rows_.size(); }
  const TrajectoryRow &row(std::size_t index) const { return rows_[index]; }
  /// Index of the row with exactly this timestamp.
  std::optional<std::size_t> find(std::uint64_t timestamp_ns) const;
  /// Index of the row nearest to @p timestamp_ns that is within @p max_diff_ns
  /// of it (either side) and has `used[index] == 0`; the earlier row on a tie.
  /// @param used one flag per row (a shorter span counts the rest as unused).
  std::optional<std::size_t> findNearest(std::uint64_t timestamp_ns,
                                         std::uint64_t max_diff_ns,
                                         std::span<const char> used) const;

  TrajectoryStamp stamp() const { return stamp_; }
  void setStamp(TrajectoryStamp stamp) { stamp_ = stamp; }

  /// The deskew mode the producer wrote in the header of the file: the token
  /// after `# deskew = ` (`translation`, `rotation-only` or `off`, as
  /// tumHeaderLines() writes it), or empty when the file does not say (the CSV,
  /// or a TUM file of another tool).
  const std::string &deskewMode() const { return deskew_mode_; }
  void setDeskewMode(std::string mode) { deskew_mode_ = std::move(mode); }

private:
  std::vector<TrajectoryRow> rows_;
  std::map<std::uint64_t, std::size_t> index_;
  TrajectoryStamp stamp_ = TrajectoryStamp::ScanStart;
  std::string deskew_mode_;
};

/// Parses the CSV `bench_slam --trajectory` writes, or any producer of the
/// same columns. The first line is the header; the columns `timestamp_ns, x, y,
/// z, roll, pitch, yaw` are found by name and any other column is ignored (so
/// are blank lines). \p source names the input in error messages. The stamps
/// are those of the scans' first points (TrajectoryStamp::ScanStart).
/// \throws std::runtime_error naming the line for a missing column, a missing
///         or malformed (or non-finite) number, or a repeated timestamp.
Trajectory parseTrajectoryCsv(std::istream &input, const std::string &source);

/// parseTrajectoryCsv() of a file. \throws std::runtime_error if it cannot be
/// opened.
Trajectory loadTrajectoryCsv(const std::filesystem::path &path);

/// Parses a trajectory of either format, told apart by content: when the first
/// non-blank line has a comma and the column name `timestamp_ns` the input is
/// the bench_slam CSV (parseTrajectoryCsv()), otherwise it is TUM
/// (readTumTrajectory(): `t x y z qx qy qz qw`, `#` lines). TUM stamps are the
/// scan ends (TrajectoryStamp::ScanEnd) and the header's
/// `# deskew = <mode>` token, if any, goes to Trajectory::deskewMode().
/// \throws std::runtime_error as the two parsers do.
Trajectory parseTrajectory(std::istream &input, const std::string &source);

/// parseTrajectory() of a file. \throws std::runtime_error if it cannot be
/// opened.
Trajectory loadTrajectory(const std::filesystem::path &path);

/// The warning for a trajectory whose header names another deskew mode than
/// the one the dense cloud is built in (DenseCloudParameters::deskewMode()), or
/// nullopt. The three modes place the poses differently: translation at the
/// scan end, rotation-only with the translation about mid-scan, off as a scan
/// average, so a dense cloud in another mode puts the points off by about the
/// motion over the scan. The message (one line) names both modes, says what
/// goes wrong and gives the dense_cloud option of the trajectory's mode
/// (`--deskew-translation on`, `--deskew-translation off` or `--no-deskew`).
/// A trajectory that does not say (the CSV, other tools), or whose token is not
/// one of the three, gives none.
std::optional<std::string> trajectoryModeWarning(const Trajectory &trajectory,
                                                 std::string_view dense_mode);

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

  /// The deskew mode these parameters build the cloud in, as the `# deskew = `
  /// token of a TUM header (tumHeaderLines()): `translation` if the points are
  /// deskewed with their translation, `rotation-only` if only the rotation is
  /// compensated, `off` if nothing is. Deskewing needs `deskew`, `with_imu` and
  /// `points_per_second > 0` (DenseScanProcessor deskews nothing without it).
  std::string_view deskewMode() const {
    const bool deskewed = deskew && with_imu && points_per_second > 0;
    if (deskewed && deskew_translation) {
      return "translation";
    }
    return deskewed ? "rotation-only" : "off";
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

  std::size_t occupiedVoxels() const { return occupied_.size(); }

private:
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
 * `ImuScanSynchronizer::scanEndTimestamp()` for a ScanEnd one: exactly, else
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
  /// Trajectory rows that matched no scan (final after finish()).
  std::size_t unmatchedRows() const;

private:
  void drain(bool flush);
  void processFront();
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
