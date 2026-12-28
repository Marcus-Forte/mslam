#include "mslam/slam/DenseCloudExport.hh"
#include "mslam/slam/PbscanIO.hh"

#include <utility>

namespace mslam {

DenseCloudExportResult exportDenseCloud(
    const std::filesystem::path &recording, const Trajectory &trajectory,
    const DenseCloudParameters &parameters, PlyPointCloudWriter &writer,
    std::shared_ptr<spdlog::logger> logger) {
  DenseCloudBuilder builder(
      parameters, trajectory,
      [&writer](const PointCloud &cloud) { writer.write(cloud); },
      std::move(logger));
  replayRecording(
      recording,
      [&builder](const msensor::IMUData &imu) { builder.pushImu(imu); },
      [&builder](Scan &&scan) { builder.pushScan(std::move(scan)); });
  builder.finish();

  DenseCloudExportResult result;
  result.stats = builder.stats();
  result.sync = builder.syncStats();
  result.trajectory_rows = trajectory.size();
  result.unmatched_rows = builder.unmatchedRows();
  return result;
}

} // namespace mslam
