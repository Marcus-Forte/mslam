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
      logger_(std::move(logger)), options_(std::move(options)) {}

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

void SlamRunner::noteReplaced(std::uint64_t id, RequestKind kind) {
  if (superseded_.size() >= kMaxSuperseded) {
    superseded_.erase(superseded_.begin());
  }
  superseded_.push_back({id, kind, RequestResult::Superseded, {}});
}

std::uint64_t SlamRunner::requestSetPose(const AlignmentHint &hint,
                                         bool has_z) {
  std::lock_guard lock(request_mutex_);
  const std::uint64_t id = next_request_id_++;
  if (pending_pose_) {
    noteReplaced(pending_pose_->id, RequestKind::SetPose);
  }
  pending_pose_ = PendingPose{id, hint, has_z};
  requests_pending_.store(true);
  return id;
}

std::uint64_t SlamRunner::requestSetMode(SlamMode mode) {
  std::lock_guard lock(request_mutex_);
  const std::uint64_t id = next_request_id_++;
  if (pending_mode_) {
    noteReplaced(pending_mode_->id, RequestKind::SetMode);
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

bool SlamRunner::passSavePoint() {
  takeFrames(); // a save has what arrived until now
  return !options_.save_point || options_.save_point(pipeline_);
}

void SlamRunner::takeFrames() {
  if (!options_.camera) {
    return;
  }
  const bool running = running_.load();
  // At most a queue's worth, so a fast camera cannot keep the loop here.
  for (std::size_t left = options_.camera->capacity(); left > 0; --left) {
    auto frame = options_.camera->tryPop();
    if (!frame) {
      return;
    }
    if (running) {
      pipeline_.pushFrame(std::move(frame));
    }
  }
}

void SlamRunner::takeImuSamples(SensorInput &sensors) {
  while (const auto imu_sample = sensors.nextImu()) {
    pipeline_.pushImu(*imu_sample);
  }
}

void SlamRunner::reportDrops(const SensorInput &sensors,
                             std::size_t &reported) {
  const std::size_t drops = sensors.droppedScans();
  if (drops == reported) {
    return;
  }
  logger_->warn("Dropped {} scan(s) that were not processed in time ({} "
                "in total)",
                drops - reported, drops);
  reported = drops;
  dropped_scans_.store(drops);
}

bool SlamRunner::holdNextScan(SensorInput &sensors, HeldScan &held) {
  auto scan = sensors.nextScan();
  if (!scan || scan->points.empty()) {
    return false;
  }
  held = {std::move(scan), Clock::now()};
  return true;
}

bool SlamRunner::imuWaitOver(const HeldScan &held) {
  if (pipeline_.imuCovers(*held.scan)) {
    return true;
  }
  if (Clock::now() - held.since < options_.max_imu_wait) {
    return false;
  }
  ++imu_wait_timeouts_;
  logger_->warn("IMU data for the scan @ {} did not arrive within {} ms; "
                "processing it with what is there",
                held.scan->header.timestamp, options_.max_imu_wait.count());
  return true;
}

void SlamRunner::processHeldScan(const Scan &scan) {
  // The seam, then whatever it (or another thread, since the top of the
  // loop) asked for: applied exactly before this scan.
  if (options_.before_scan) {
    options_.before_scan(processed_scans_.load() + 1);
  }
  passSavePoint();
  applyPendingRequests();

  pipeline_.processSyncedScan(scan);
  processed_scans_.fetch_add(1);
}

void SlamRunner::run(const std::atomic<bool> &stop_requested) {
  using namespace std::chrono_literals;

  pipeline_.publishPose();
  running_.store(true);
  logger_->info("SLAM processing started");

  SensorInput sensors(lidar_, imu_, with_lidar_, with_imu_, options_.input);
  HeldScan held;
  std::size_t reported_drops = 0;

  while (!stop_requested.load()) {
    // The flag first, then the save point: a save asked for before a Reset is
    // copied before the run is dropped.
    const bool reset = reset_requested_.load();
    if (!passSavePoint() && reset) {
      std::this_thread::sleep_for(1ms);
      continue;
    }
    if (reset) {
      reset_requested_.store(false); // only this thread clears it
      pipeline_.reset();
      held.scan.reset(); // belongs to the state that was just cleared
    }
    // Also while stopped, and without stopping: a request is not a reset.
    applyPendingRequests();

    if (!running_.load()) {
      held.since = Clock::now(); // the wait starts when processing resumes
      std::this_thread::sleep_for(10ms);
      continue;
    }

    if (with_imu_) {
      takeImuSamples(sensors);
    }
    reportDrops(sensors, reported_drops);

    if (!held.scan && !holdNextScan(sensors, held)) {
      std::this_thread::sleep_for(1ms);
      continue;
    }
    if (!imuWaitOver(held)) {
      std::this_thread::sleep_for(500us);
      continue;
    }
    processHeldScan(*held.scan);
    held.scan.reset();
  }
  takeFrames(); // what arrived during the last scan
}

} // namespace mslam
