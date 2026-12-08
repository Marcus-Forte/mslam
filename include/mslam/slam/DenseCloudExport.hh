#pragma once

#include "mslam/slam/DenseCloud.hh"
#include "mslam/slam/ImuScanSync.hh"
#include "mslam/slam/PointCloudIO.hh"

#include <spdlog/logger.h>

#include <cstddef>
#include <filesystem>
#include <memory>

namespace mslam {

/// What exportDenseCloud() did.
struct DenseCloudExportResult {
  DenseCloudStats stats;
  ImuSyncStats sync;
  std::size_t trajectory_rows = 0;
  std::size_t unmatched_rows = 0; ///< rows that matched no scan
};

/// Replays @p recording (a `.pbscan`) against @p trajectory with a
/// DenseCloudBuilder and appends the points of every used scan to @p writer,
/// scan by scan. The writer is not finished: that is up to the caller, which
/// also decides what an empty result means.
/// \throws std::runtime_error if the recording cannot be read or the writer
///         fails.
DenseCloudExportResult exportDenseCloud(const std::filesystem::path &recording,
                                        const Trajectory &trajectory,
                                        const DenseCloudParameters &parameters,
                                        PlyPointCloudWriter &writer,
                                        std::shared_ptr<spdlog::logger> logger);

} // namespace mslam
