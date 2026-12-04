#pragma once

// Feeds recorded records to SlamPipeline in recording order, with the same
// calls as the live loop and test/bench_slam.cc: IMU samples are pushed as they
// come, and each scan waits in a queue until the IMU stream covers its end (or
// the recording ends). Shared by the native replay, the node replay and the
// browser API, so they cannot drift apart.

#include "FlatRecording.hh"

#include "mslam/config/IConfig.hh"
#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/Slam.hh"
#include "mslam/slam/SlamOutput.hh"
#include "mslam/slam/SlamPipeline.hh"

#include <spdlog/logger.h>

#include <array>
#include <cstdint>
#include <deque>
#include <memory>
#include <vector>

namespace mslam::replay {

/// What one processed scan produced: the pose after it and what the SLAM spent
/// on it.
struct ScanResult {
  std::uint64_t timestamp_ns = 0;
  std::array<double, 6> pose{}; ///< x y z roll pitch yaw: the published pose
                                ///< (map frame with pose graph)
  double slam_ms = 0.0;
};

/// Keeps what the pipeline publishes for the caller, which reads it and clears
/// it. Single-threaded.
class CollectingOutput final : public ISlamOutput {
public:
  void updatePose(const Pose3D &) override {}
  /// The back end moved the map: the caller drops what it shows and takes the
  /// re-sent map.
  void clearMap() override {
    map_.clear();
    cleared_ = true;
  }
  void updateTransformedScan(PointCloud scan) override {
    scan_ = std::move(scan);
  }
  using ISlamOutput::updateMapIncrement;
  void updateMapIncrement(PointCloud increment) override {
    map_.insert(map_.end(), increment.begin(), increment.end());
  }
  void reset() override {
    map_.clear();
    scan_.clear();
    cleared_ = true;
  }

  /// Points the map gained since the last clearMapIncrements(), in order.
  const PointCloud &mapIncrements() const noexcept { return map_; }
  void clearMapIncrements() { map_.clear(); }
  /// The last scan, in the map frame.
  const PointCloud &scan() const noexcept { return scan_; }
  /// True once the map was cleared (clearMap() or reset()) since the last
  /// clearFlags().
  bool cleared() const noexcept { return cleared_; }
  void clearFlags() noexcept { cleared_ = false; }

private:
  PointCloud map_;
  PointCloud scan_;
  bool cleared_ = false;
};

class Replayer {
public:
  Replayer(SlamConfiguration config, std::shared_ptr<spdlog::logger> logger);
  Replayer(const Replayer &) = delete;
  Replayer &operator=(const Replayer &) = delete;

  /// The next record of the recording. Processes every scan the IMU stream now
  /// covers.
  void push(flat::Record &&record);
  /// End of the recording: processes the scans still waiting, then closes the
  /// pipeline.
  void finish();

  /// Scans processed so far.
  std::uint64_t scans() const noexcept { return scans_; }
  /// One entry per scan processed since the last clearResults().
  const std::vector<ScanResult> &results() const noexcept { return results_; }
  void clearResults() { results_.clear(); }

  /// The pose the output gets now (map frame once a loop closed): x y z roll
  /// pitch yaw.
  std::array<double, 6> publishedPose() const;
  /// The odometry pose: Slam::getPose(), before any loop correction.
  std::array<double, 6> odometryPose() const;

  CollectingOutput &output() noexcept { return output_; }
  Slam &slam() noexcept { return slam_; }
  const Slam &slam() const noexcept { return slam_; }
  SlamPipeline &pipeline() noexcept { return pipeline_; }

private:
  void drain(bool flush);
  void processFront();

  SlamConfiguration config_;
  std::shared_ptr<spdlog::logger> logger_;
  std::shared_ptr<VoxelHashMap> map_;
  CollectingOutput output_;
  Slam slam_;
  SlamPipeline pipeline_;
  std::deque<Scan> pending_;
  std::vector<ScanResult> results_;
  std::uint64_t scans_ = 0;
};

} // namespace mslam::replay
