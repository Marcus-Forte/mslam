#pragma once

// What the benchmarks and the integration suites share to run a recording
// through a SlamPipeline: the config, the mapping map, an output that keeps
// nothing and the synchronous replay.

#include "mslam/config/JsonConfig.hh"
#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/PointCloudIO.hh"
#include "mslam/slam/SlamOutput.hh"
#include "mslam/slam/SlamPipeline.hh"

#include <deque>
#include <filesystem>
#include <functional>
#include <memory>
#include <utility>

namespace mslam::replay {

/// The configuration in @p path. Throws as loadConfig() does.
inline SlamConfiguration loadSlamConfig(const std::filesystem::path &path) {
  return loadConfig(path);
}

/// The empty registration map of a mapping start, from the config's `map.*`.
inline std::shared_ptr<VoxelHashMap>
makeMappingMap(const SlamConfiguration &config) {
  auto map = std::make_shared<VoxelHashMap>(
      config.map_parameters.resolution,
      config.map_parameters.max_points_per_voxel);
  map->setNumAdjacentVoxelSearch(config.map_parameters.search_radius);
  return map;
}

/// An output that keeps nothing: the base of those that keep one thing or two.
class SilentOutput : public ISlamOutput {
public:
  void updatePose(const Pose3D &) override {}
  void updateTransformedScan(PointCloud) override {}
  void updateMapIncrement(PointCloud) override {}
  void updateMapIncrement(std::shared_ptr<const PointCloud>) override {}
  void reset() override {}
};

/// The synchronous replay, the reference of the live loop: the recording in
/// file order on this thread, every IMU sample pushed as it comes and every
/// non-empty scan held until the IMU stream has reached its end (or the
/// recording ends), as the live loop holds them.
///
/// @p process is called with each scan in turn; it hands the scan to
/// processSyncedScan() and does what the caller does around it. Returning
/// false ends the replay: nothing more reaches the pipeline. Either way the
/// pipeline is finished (SlamPipeline::finish()) before the call returns.
/// @p with_frames: the recording's camera frames go to pushFrame().
template <typename Process>
void replayThroughPipeline(SlamPipeline &pipeline,
                           const std::filesystem::path &recording,
                           Process &&process, bool with_frames = false) {
  std::deque<Scan> pending;
  bool stopped = false;
  const auto drain = [&](bool flush) {
    while (!stopped && !pending.empty() &&
           (flush || pipeline.imuCovers(pending.front()))) {
      stopped = !process(std::as_const(pending.front()));
      pending.pop_front();
    }
  };
  std::function<void(msensor::CameraFrame &&)> on_frame;
  if (with_frames) {
    on_frame = [&](msensor::CameraFrame &&frame) {
      if (!stopped) {
        pipeline.pushFrame(
            std::make_shared<const msensor::CameraFrame>(std::move(frame)));
      }
    };
  }
  replayRecording(
      recording,
      [&](const msensor::IMUData &imu) {
        if (!stopped) {
          pipeline.pushImu(imu);
          drain(false);
        }
      },
      [&](Scan &&scan) {
        if (!stopped && !scan.points.empty()) {
          pending.push_back(std::move(scan));
          drain(false);
        }
      },
      on_frame);
  drain(true);
  pipeline.finish(); // pose graph: seal the last keyframe (no-op otherwise)
}

} // namespace mslam::replay
