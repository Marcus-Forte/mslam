#pragma once

#include "mslam/config/CameraConfig.hh"
#include "mslam/slam/ImuScanSync.hh"
#include "mslam/slam/PlyIO.hh"
#include "mslam/slam/Trajectory.hh"
#include "mslam/slam/dense/CloudColorizer.hh"
#include "mslam/slam/dense/DenseCloudBuilder.hh"
#include "mslam/slam/dense/DenseCloudParameters.hh"

#include <spdlog/logger.h>

#include <cstddef>
#include <filesystem>
#include <memory>
#include <optional>

namespace mslam {

/// What exportDenseCloud() did.
struct DenseCloudExportResult {
  DenseCloudStats stats;
  ImuSyncStats sync;
  std::size_t trajectory_rows = 0;
  std::size_t unmatched_rows = 0; ///< rows that matched no scan
  /// With a camera. `stats.points_kept` then counts the points written.
  std::optional<CloudColorizer::Stats> color;
};

/// Replays @p recording (a `.pbscan`) against @p trajectory with a
/// DenseCloudBuilder and appends the points of every used scan to @p writer,
/// scan by scan. The writer is not finished: that is up to the caller, which
/// also decides what an empty result means.
///
/// With @p camera only the points that a camera frame of the recording shows
/// are written, with their colour (CloudColorizer; @p writer must take colours
/// and @p trajectory be stamped at the scan end). The voxel thinning then runs
/// on the coloured points.
/// \throws std::runtime_error if the recording cannot be read, the writer
///         fails, or the frames have another size than @p camera.
DenseCloudExportResult exportDenseCloud(
    const std::filesystem::path &recording, const Trajectory &trajectory,
    const DenseCloudParameters &parameters, PlyPointCloudWriter &writer,
    std::shared_ptr<spdlog::logger> logger,
    const std::optional<CameraCalibration> &camera = std::nullopt);

} // namespace mslam
