#include "mslam/slam/dense/DenseCloudExport.hh"
#include "mslam/slam/PbscanIO.hh"

#include <algorithm>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace mslam {

namespace {

/// Replays @p recording into @p builder, and its frames to @p on_frame if set.
DenseCloudExportResult
replay(const std::filesystem::path &recording, const Trajectory &trajectory,
       DenseCloudBuilder &builder,
       const std::function<void(msensor::CameraFrame &&)> &on_frame = {}) {
  replayRecording(
      recording,
      [&builder](const msensor::IMUData &imu) { builder.pushImu(imu); },
      [&builder](Scan &&scan) { builder.pushScan(std::move(scan)); }, on_frame);
  builder.finish();

  DenseCloudExportResult result;
  result.stats = builder.stats();
  result.sync = builder.syncStats();
  result.trajectory_rows = trajectory.size();
  result.unmatched_rows = builder.unmatchedRows();
  return result;
}

DenseCloudExportResult exportColored(const std::filesystem::path &recording,
                                     const Trajectory &trajectory,
                                     const DenseCloudParameters &parameters,
                                     PlyPointCloudWriter &writer,
                                     std::shared_ptr<spdlog::logger> logger,
                                     const CameraCalibration &camera) {
  // What hides a point from the camera may be in any scan, so the whole cloud
  // comes first and the images in a second pass over the recording.
  PointCloud cloud;
  DenseCloudBuilder builder(
      parameters, trajectory,
      [&cloud](const PointCloud &points) {
        cloud.insert(cloud.end(), points.begin(), points.end());
      },
      std::move(logger));
  std::vector<std::uint64_t> frame_stamps;
  DenseCloudExportResult result =
      replay(recording, trajectory, builder,
             [&frame_stamps](msensor::CameraFrame &&frame) {
               frame_stamps.push_back(frame.header.timestamp);
             });

  CloudColorizer colorizer(camera, trajectory, cloud, parameters.voxel_size,
                           frame_stamps);
  replayRecording(
      recording, [](const msensor::IMUData &) {}, [](Scan &&) {},
      [&colorizer](msensor::CameraFrame &&frame) {
        colorizer.addFrame(frame);
      });
  result.color = colorizer.stats();

  constexpr std::size_t k_block = 1U << 16U; // points the writer copies at once
  for (std::size_t first = 0; first < cloud.size(); first += k_block) {
    const std::size_t count = std::min(k_block, cloud.size() - first);
    writer.write(std::span(cloud).subspan(first, count),
                 colorizer.colors().subspan(first, count));
  }
  return result;
}

} // namespace

DenseCloudExportResult exportDenseCloud(
    const std::filesystem::path &recording, const Trajectory &trajectory,
    const DenseCloudParameters &parameters, PlyPointCloudWriter &writer,
    std::shared_ptr<spdlog::logger> logger,
    const std::optional<CameraCalibration> &camera) {
  if (camera) {
    return exportColored(recording, trajectory, parameters, writer,
                         std::move(logger), *camera);
  }
  DenseCloudBuilder builder(
      parameters, trajectory,
      [&writer](const PointCloud &cloud) { writer.write(cloud); },
      std::move(logger));
  return replay(recording, trajectory, builder);
}

} // namespace mslam
