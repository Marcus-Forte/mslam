#include "mslam/slam/dense/DenseCloudExport.hh"
#include "mslam/slam/PbscanIO.hh"

#include <functional>
#include <optional>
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
                                     DenseCloudParameters parameters,
                                     PlyPointCloudWriter &writer,
                                     std::shared_ptr<spdlog::logger> logger,
                                     const CameraCalibration &camera) {
  // The first point of a voxel may be one without a colour, so the thinning
  // comes after the colours.
  std::optional<GlobalVoxelFilter> voxel_filter;
  if (parameters.voxel_size > 0.0F) {
    voxel_filter.emplace(std::exchange(parameters.voxel_size, 0.0F));
  }
  CloudColorizer colorizer(camera, trajectory,
                           [&](PointCloud &cloud, std::vector<Rgb> &colors) {
                             if (voxel_filter) {
                               voxel_filter->apply(cloud, colors);
                             }
                             writer.write(cloud, colors);
                           });
  // The sink needs the builder, which needs the sink.
  const DenseCloudBuilder *scans = nullptr;
  DenseCloudBuilder builder(
      parameters, trajectory,
      [&](const PointCloud &cloud) {
        colorizer.addCloud(cloud, scans->scanMiddle());
      },
      std::move(logger));
  scans = &builder;
  DenseCloudExportResult result =
      replay(recording, trajectory, builder, [&](msensor::CameraFrame &&frame) {
        colorizer.addFrame(std::move(frame));
      });
  colorizer.finish();
  result.stats.points_kept = writer.pointCount();
  result.color = colorizer.stats();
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
