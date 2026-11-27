#include "Replayer.hh"

#include <chrono>

namespace mslam::replay {

namespace {

std::shared_ptr<VoxelHashMap> makeMap(const SlamConfiguration &config) {
  auto map = std::make_shared<VoxelHashMap>(config.map_parameters.resolution,
                                            config.map_parameters.max_points_per_voxel);
  map->setNumAdjacentVoxelSearch(config.map_parameters.search_radius);
  return map;
}

} // namespace

Replayer::Replayer(SlamConfiguration config, std::shared_ptr<spdlog::logger> logger)
    : config_(std::move(config)),
      logger_(std::move(logger)),
      map_(makeMap(config_)),
      slam_(logger_, config_, map_),
      pipeline_(slam_, config_, logger_, output_) {}

void Replayer::push(flat::Record &&record) {
  if (record.kind == flat::Kind::Imu) {
    pipeline_.pushImu(record.imu);
    drain(false);
  } else if (!record.scan.points.empty()) {
    // Empty scans are skipped, as bench_slam does.
    pending_.push_back(std::move(record.scan));
    drain(false);
  }
}

void Replayer::finish() {
  drain(true);
  pipeline_.finish(); // pose graph only: seal the last keyframe, drain
}

void Replayer::drain(bool flush) {
  while (!pending_.empty() && (flush || pipeline_.imuCovers(pending_.front()))) {
    processFront();
  }
}

std::array<double, 6> Replayer::publishedPose() const {
  const auto pose = pipeline_.publishedPose();
  std::array<double, 6> out{};
  for (std::size_t i = 0; i < out.size(); ++i) {
    out[i] = pose[i];
  }
  return out;
}

std::array<double, 6> Replayer::odometryPose() const {
  const auto pose = slam_.getPose();
  std::array<double, 6> out{};
  for (std::size_t i = 0; i < out.size(); ++i) {
    out[i] = pose[i];
  }
  return out;
}

void Replayer::processFront() {
  using Clock = std::chrono::steady_clock;
  const auto start = Clock::now();
  pipeline_.processSyncedScan(pending_.front());
  const auto elapsed = std::chrono::duration<double, std::milli>(Clock::now() - start);

  ScanResult result;
  result.timestamp_ns = pending_.front().header.timestamp;
  const auto pose = pipeline_.publishedPose();
  for (std::size_t i = 0; i < result.pose.size(); ++i) {
    result.pose[i] = pose[i];
  }
  result.slam_ms = elapsed.count();
  results_.push_back(result);

  pending_.pop_front();
  ++scans_;
}

} // namespace mslam::replay
