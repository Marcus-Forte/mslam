#pragma once

#include "mslam/common/Points.hh"
#include "mslam/slam/Deskew.hh"
#include "mslam/slam/ImuExtrinsic.hh"
#include "mslam/slam/ImuScanSync.hh"
#include "mslam/slam/Trajectory.hh"
#include "mslam/slam/dense/DenseCloudParameters.hh"
#include "mslam/slam/dense/DenseScanProcessor.hh"
#include "mslam/slam/dense/GlobalVoxelFilter.hh"

#include "msensor/interface/IImu.hh"

#include <spdlog/logger.h>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

namespace mslam {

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
