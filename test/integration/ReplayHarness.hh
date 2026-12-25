#pragma once

// What the integration suites share: the live loop fed by the playback driver
// on its own thread, and the output that counts what the pipeline finished.
// The synchronous replay is PipelineReplay.hh, shared with the benchmarks.
//
// The live run is deterministic: the sensor input blocks the playback thread
// instead of dropping (SensorOverflow::Block), the playback is unpaced, the IMU
// wait is far longer than any scheduling stall, and the run starts and stops
// on events, not on sleeps. Nothing in it is decided by the wall clock.

#include "../PipelineReplay.hh"
#include "msensor/interface/IImu.hh"
#include "msensor/interface/ILidar.hh"
#include "msensor/recorder/recording_driver.hh"
#include "mslam/config/Configuration.hh"
#include "mslam/slam/SlamOutput.hh"
#include "mslam/slam/SlamPipeline.hh"
#include "mslam/slam/SlamRunner.hh"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>
#include <vector>

namespace mslam::integration {

using namespace std::chrono_literals;

// The live run takes no decision on the wall clock as long as the playback
// thread is never starved for this long. A scan whose IMU samples never arrive
// (a recording that ends on a scan) is processed after this wait.
inline constexpr auto k_max_imu_wait = 30s;
// Fails the test instead of hanging if the live run cannot finish.
inline constexpr auto k_watchdog = 180s;

/// Every registered scan's published trust (ISlamOutput::updateTrust; the
/// nullopt of a reset is skipped). Written on the SLAM thread; read it once the
/// run is over.
class TrustRecord {
public:
  void record(const std::optional<PoseTrust> &trust) {
    if (trust) {
      std::lock_guard lock(mutex_);
      values_.push_back(*trust);
    }
  }
  std::vector<PoseTrust> values() const {
    std::lock_guard lock(mutex_);
    return values_;
  }

private:
  mutable std::mutex mutex_;
  std::vector<PoseTrust> values_;
};

/// Counts the scans the pipeline finished: it publishes exactly one transformed
/// scan per processed scan, in every strategy and mode (a pose-graph run
/// publishes map increments only for newly owned voxels, a localization run
/// none, so those do not count scans).
class CountingOutput final : public replay::SilentOutput {
public:
  void updateTransformedScan(PointCloud) override {
    processed_scans_.fetch_add(1);
  }
  void updateTrust(const std::optional<PoseTrust> &trust) override {
    trust_.record(trust);
  }

  std::size_t processedScans() const { return processed_scans_.load(); }
  std::vector<PoseTrust> trust() const { return trust_.values(); }

private:
  std::atomic<std::size_t> processed_scans_{0};
  TrustRecord trust_;
};

/// Keeps the trust only (the synchronous replays).
class TrustOutput final : public replay::SilentOutput {
public:
  void updateTrust(const std::optional<PoseTrust> &trust) override {
    trust_.record(trust);
  }

  std::vector<PoseTrust> trust() const { return trust_.values(); }

private:
  TrustRecord trust_;
};

/// Bit equality of the published trust of two runs, scan by scan.
inline bool sameTrust(const std::vector<PoseTrust> &a,
                      const std::vector<PoseTrust> &b) {
  return std::equal(a.begin(), a.end(), b.begin(), b.end(),
                    [](const PoseTrust &x, const PoseTrust &y) {
                      return x.position_sigma_m == y.position_sigma_m &&
                             x.rotation_sigma_rad == y.rotation_sigma_rad &&
                             x.poorly_constrained == y.poorly_constrained;
                    });
}

/// The playback driver as the loop's sensors. It starts the playback when the
/// loop has registered its callbacks (so no sample is emitted into the void and
/// no sleep is needed), and counts the scans it hands over.
class ReplaySource final : public msensor::ILidar, public msensor::IImu {
public:
  ReplaySource(std::shared_ptr<msensor::RecordingSensorDriver> driver,
               bool with_lidar, bool with_imu)
      : driver_(std::move(driver)), needs_lidar_(with_lidar),
        needs_imu_(with_imu) {}

  void init() override { driver_->init(); }
  void startSampling() override {} // started by the registrations
  void stopSampling() override { driver_->stopSampling(); }

  void setScanCallback(ScanCallback callback) override {
    if (!callback) {
      driver_->setScanCallback({});
      return;
    }
    driver_->setScanCallback(
        [this, callback = std::move(callback)](msensor::Scan3DI scan) {
          if (!scan.points.empty()) {
            emitted_scans_.fetch_add(1); // the loop skips empty scans
          }
          callback(std::move(scan));
        });
    has_lidar_ = true;
    startWhenRegistered();
  }

  void setImuCallback(ImuCallback callback) override {
    const bool registering = static_cast<bool>(callback);
    driver_->setImuCallback(std::move(callback));
    if (registering) {
      has_imu_ = true;
      startWhenRegistered();
    }
  }

  /// True once the whole recording was handed over.
  bool finished() const { return driver_->isFinished(); }
  std::size_t emittedScans() const { return emitted_scans_.load(); }

private:
  // Both registrations come from the loop thread, one after the other.
  void startWhenRegistered() {
    if (started_ || (needs_lidar_ && !has_lidar_) ||
        (needs_imu_ && !has_imu_)) {
      return;
    }
    started_ = true;
    driver_->startSampling();
  }

  std::shared_ptr<msensor::RecordingSensorDriver> driver_;
  bool needs_lidar_;
  bool needs_imu_;
  bool has_lidar_ = false;
  bool has_imu_ = false;
  bool started_ = false;
  std::atomic<std::size_t> emitted_scans_{0};
};

/// What a live run observed besides the pipeline's own result.
struct LiveOutcome {
  std::size_t emitted_scans = 0;
  std::size_t dropped_scans = 0;
  std::size_t imu_wait_timeouts = 0;
  bool finished = false; ///< false: the watchdog ended the run
};

/// Runs @p pipeline (already built, with an output whose finished-scan count
/// @p processed_scans returns) over @p recording through the live loop, until
/// every scan the playback handed over has been processed.
///
/// @p save_point is SlamRunnerOptions::save_point.
///
/// @p before_scan, when set, is SlamRunnerOptions::before_scan with the runner
/// handed in: a request made there is applied before that scan, as the
/// synchronous replay applies a switch (see SlamRunnerOptions).
inline LiveOutcome runLiveLoop(
    SlamPipeline &pipeline, const SlamConfiguration &config,
    const std::shared_ptr<spdlog::logger> &logger,
    const std::filesystem::path &recording,
    const std::function<std::size_t()> &processed_scans,
    const std::function<void(SlamRunner &, std::size_t)> &before_scan = {},
    std::function<bool(const SlamPipeline &)> save_point = {}) {
  // Speed 0: unpaced. The blocking sensor input holds the playback thread
  // back, so the replay runs exactly as fast as the SLAM takes the data.
  auto driver =
      std::make_shared<msensor::RecordingSensorDriver>(recording, 0.0);
  auto source = std::make_shared<ReplaySource>(driver, config.with_lidar,
                                               config.with_imu);
  source->init();

  SlamRunnerOptions options;
  options.max_imu_wait = k_max_imu_wait;
  options.input.overflow = SensorOverflow::Block;
  options.save_point = std::move(save_point);
  SlamRunner *runner_ptr = nullptr; // set below, before the loop runs
  if (before_scan) {
    options.before_scan = [&runner_ptr, &before_scan](std::size_t next_scan) {
      before_scan(*runner_ptr, next_scan);
    };
  }
  SlamRunner runner(pipeline, source, source, config, logger, options);
  runner_ptr = &runner;

  // The live loop stays alive when the sensors go quiet, so end the run when
  // every scan the playback handed over has been processed.
  std::atomic<bool> stop_requested{false};
  std::atomic<bool> finished{false};
  std::thread watcher([&] {
    const auto deadline = std::chrono::steady_clock::now() + k_watchdog;
    while (std::chrono::steady_clock::now() < deadline) {
      if (source->finished() && processed_scans() == source->emittedScans()) {
        finished.store(true);
        break;
      }
      std::this_thread::sleep_for(1ms);
    }
    stop_requested.store(true);
  });

  runner.run(stop_requested);
  watcher.join();
  source->stopSampling();

  LiveOutcome outcome;
  outcome.emitted_scans = source->emittedScans();
  outcome.dropped_scans = runner.droppedScans();
  outcome.imu_wait_timeouts = runner.imuWaitTimeouts();
  outcome.finished = finished.load();
  return outcome;
}

} // namespace mslam::integration
