#include "mslam/slam/SlamRunner.hh"

#include "mslam/slam/SensorInput.hh"

#include <chrono>
#include <thread>
#include <utility>
#include <vector>

namespace mslam {

SlamRunner::SlamRunner(SlamPipeline &pipeline,
                       std::shared_ptr<msensor::ILidar> lidar,
                       std::shared_ptr<msensor::IImu> imu,
                       const SlamConfiguration &config,
                       std::shared_ptr<spdlog::logger> logger,
                       SlamRunnerOptions options)
    : pipeline_(pipeline), lidar_(std::move(lidar)), imu_(std::move(imu)),
      with_imu_(config.with_imu), with_lidar_(config.with_lidar),
      logger_(std::move(logger)), options_(options) {}

void SlamRunner::startProcessing() {
  running_.store(true);
  logger_->info("SLAM processing started");
}

void SlamRunner::stopProcessing() {
  running_.store(false);
  logger_->info("SLAM processing stopped");
}

void SlamRunner::requestReset() {
  // Stop right away so no further scan is taken in the meantime; the state
  // itself is cleared by the loop thread, between scans.
  running_.store(false);
  reset_requested_.store(true);
}

std::uint64_t SlamRunner::requestSetPose(const AlignmentHint &hint,
                                         bool has_z) {
  std::lock_guard lock(request_mutex_);
  const std::uint64_t id = next_request_id_++;
  if (pending_pose_) {
    if (superseded_.size() >= kMaxSuperseded) {
      superseded_.erase(superseded_.begin());
    }
    superseded_.push_back({pending_pose_->id,
                           RequestKind::SetPose,
                           RequestResult::Superseded,
                           {}});
  }
  pending_pose_ = PendingPose{id, hint, has_z};
  requests_pending_.store(true);
  return id;
}

std::uint64_t SlamRunner::requestSetMode(SlamMode mode) {
  std::lock_guard lock(request_mutex_);
  const std::uint64_t id = next_request_id_++;
  if (pending_mode_) {
    if (superseded_.size() >= kMaxSuperseded) {
      superseded_.erase(superseded_.begin());
    }
    superseded_.push_back({pending_mode_->id,
                           RequestKind::SetMode,
                           RequestResult::Superseded,
                           {}});
  }
  pending_mode_ = PendingMode{id, mode};
  requests_pending_.store(true);
  return id;
}

std::optional<std::string> SlamRunner::modeSwitchUnavailable() const {
  if (!with_imu_ || !with_lidar_) {
    return "a mode switch needs both the IMU and the LiDAR (imu and lidar "
           "are not both on in the configuration)";
  }
  return std::nullopt;
}

void SlamRunner::applyPendingRequests() {
  if (!requests_pending_.load()) {
    return;
  }
  std::optional<PendingMode> mode;
  std::optional<PendingPose> pose;
  std::vector<RequestOutcome> superseded;
  {
    std::lock_guard lock(request_mutex_);
    mode = std::exchange(pending_mode_, std::nullopt);
    pose = std::exchange(pending_pose_, std::nullopt);
    superseded.swap(superseded_);
    requests_pending_.store(false);
  }
  for (const RequestOutcome &outcome : superseded) {
    pipeline_.noteSuperseded(outcome.id, outcome.kind);
  }
  if (mode) {
    pipeline_.applyModeRequest(mode->id, mode->mode);
  }
  if (pose) {
    pipeline_.setPose(pose->hint, pose->has_z, pose->id);
  }
}

bool SlamRunner::applyPendingReset() {
  if (reset_requested_.exchange(false)) {
    pipeline_.reset();
    return true;
  }
  return false;
}

void SlamRunner::run(const std::atomic<bool> &stop_requested) {
  using namespace std::chrono_literals;
  using Clock = std::chrono::steady_clock;

  pipeline_.publishPose();
  running_.store(true);
  logger_->info("SLAM processing started");

  SensorInput sensors(lidar_, imu_, with_lidar_, with_imu_, options_.input);
  // The scan being held until its IMU window is complete.
  std::shared_ptr<const Scan> held_scan;
  Clock::time_point held_since;
  std::size_t reported_drops = 0;

  while (!stop_requested.load()) {
    if (applyPendingReset()) {
      held_scan.reset(); // belongs to the state that was just cleared
    }
    // Also while stopped, and without stopping: a request is not a reset.
    applyPendingRequests();

    if (!running_.load()) {
      held_since = Clock::now(); // the wait starts when processing resumes
      std::this_thread::sleep_for(10ms);
      continue;
    }

    if (with_imu_) {
      while (const auto imu_sample = sensors.nextImu()) {
        pipeline_.pushImu(*imu_sample);
      }
    }

    if (const auto drops = sensors.droppedScans(); drops != reported_drops) {
      logger_->warn("Dropped {} scan(s) that were not processed in time ({} "
                    "in total)",
                    drops - reported_drops, drops);
      reported_drops = drops;
      dropped_scans_.store(drops);
    }

    if (!held_scan) {
      auto scan = sensors.nextScan();
      if (!scan || scan->points.empty()) {
        std::this_thread::sleep_for(1ms);
        continue;
      }
      held_scan = std::move(scan);
      held_since = Clock::now();
    }

    if (!pipeline_.imuCovers(*held_scan)) {
      if (Clock::now() - held_since < options_.max_imu_wait) {
        std::this_thread::sleep_for(500us);
        continue;
      }
      ++imu_wait_timeouts_;
      logger_->warn("IMU data for the scan @ {} did not arrive within {} ms; "
                    "processing it with what is there",
                    held_scan->header.timestamp, options_.max_imu_wait.count());
    }

    // The seam, then whatever it (or another thread, since the top of the
    // loop) asked for: applied exactly before this scan.
    if (options_.before_scan) {
      options_.before_scan(processed_scans_.load() + 1);
    }
    applyPendingRequests();

    pipeline_.processSyncedScan(*held_scan);
    processed_scans_.fetch_add(1);
    held_scan.reset();
  }
}

} // namespace mslam
