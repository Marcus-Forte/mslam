#pragma once

#include "mslam/config/Configuration.hh"
#include "mslam/slam/SensorInput.hh"
#include "mslam/slam/SlamOutput.hh"
#include "mslam/slam/SlamPipeline.hh"

#include "msensor/bus/topic.hh"
#include "msensor/interface/ICamera.hh"
#include "msensor/interface/IImu.hh"
#include "msensor/interface/ILidar.hh"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <spdlog/logger.h>
#include <string>
#include <vector>

namespace mslam {

/// How long a scan waits for the IMU samples up to its end before it is
/// processed with what has arrived (the default of
/// SlamRunnerOptions::max_imu_wait). The data: the Mid360 gives a scan every
/// 48 ms (9600 points at 200 kpts/s) and an IMU sample about every 5 ms. 50 ms
/// is about one scan period, or ten IMU periods of slack. A stalled or absent
/// IMU stream delays each scan by this much at worst, but never blocks it.
inline constexpr std::chrono::milliseconds kMaxImuWait{50};

/// How the loop takes its input. The defaults are the live behaviour.
struct SlamRunnerOptions {
  /// How long a scan waits for the IMU samples up to its end; see kMaxImuWait,
  /// the default.
  std::chrono::milliseconds max_imu_wait = kMaxImuWait;
  /// Queue depths and overflow policy of the sensor input. With
  /// SensorOverflow::Block and a long max_imu_wait the loop loses nothing and
  /// takes no decision on the wall clock, so replaying a recording gives the
  /// same result on every run (the integration test relies on it).
  SensorInputOptions input;
  /// A seam for deterministic tests, null in the program. Called on the loop
  /// thread right before the pending control requests are applied for the scan
  /// about to be processed, with that scan's 1-based index (scans this run()
  /// has handed to the pipeline, plus one). A request made from inside it (the
  /// runner is reentrant there: no lock is held) is applied before that scan,
  /// which is exactly where `bench_slam --switch N=mode` applies it, so a live
  /// run can be compared with the synchronous replay bit for bit. Not for
  /// production: the hook runs inside the loop and must be quick.
  std::function<void(std::size_t next_scan)> before_scan;
  /// Camera frames for the keyframes' images, polled by the loop without ever
  /// waiting; those that arrive while it is stopped are discarded. Null: none.
  std::shared_ptr<msensor::Subscription<msensor::CameraFrame>> camera;
  /// Called on the loop thread between two scans, also while stopped, and right
  /// before the requests of the scan about to be processed, each time after the
  /// queued camera frames: a save of the run takes its copy here
  /// (RunSaver::poll()). False: the copy could not be taken yet, so a pending
  /// Reset waits, and with it the loop. Null: none.
  std::function<bool(const SlamPipeline &)> save_point;
};

/**
 * @brief The live SLAM loop: pulls scans and IMU samples from the sensors and
 * feeds them to a SlamPipeline.
 *
 * It owns the loop and its control state only. The estimator, the map and
 * the output sink are the pipeline's; stopping is signalled by the caller
 * (see run()), so the runner installs no signal handlers.
 *
 * A scan is paired with the IMU samples of its own time window (see
 * SlamPipeline): the loop feeds every IMU sample to the pipeline as it
 * arrives and holds the scan until the IMU has reached its end, for at most
 * kMaxImuWait. Scans are never reordered; if scans arrive faster than they
 * are processed the sensor queue keeps only the newest one and the dropped
 * scans are counted and logged.
 *
 * Start, stop and reset requests (ISlamControl) may come from any thread. They
 * are applied by the loop between two scans, so a reset never races with a scan
 * being processed.
 *
 * Set-pose and set-mode requests follow the same rule, and are applied also
 * while the loop is stopped, without stopping it. The runner keeps one pending
 * slot per kind under a mutex; a newer request replaces a pending one of its
 * kind, which ends as superseded (told to the pipeline, hence to the status,
 * when the loop next looks at its slots). When both slots are full the mode is
 * applied first and then the pose, so a pose meant for the new mode meets it
 * (a pose sent with a mode switch that changes the mode to mapping is refused
 * through the status, with its id). Ids come from one counter, from 1, and are
 * assigned inside the lock, so the id order is the order the slots saw.
 */
class SlamRunner : public ISlamControl {
public:
  SlamRunner(SlamPipeline &pipeline, std::shared_ptr<msensor::ILidar> lidar,
             std::shared_ptr<msensor::IImu> imu,
             const SlamConfiguration &config,
             std::shared_ptr<spdlog::logger> logger,
             SlamRunnerOptions options = {});

  /// Runs until @p stop_requested becomes true. May be called from a signal
  /// handler's flag: only an atomic load is done on it.
  void run(const std::atomic<bool> &stop_requested);

  void startProcessing() override;
  void stopProcessing() override;
  void requestReset() override;
  std::uint64_t requestSetPose(const AlignmentHint &hint, bool has_z) override;
  std::uint64_t requestSetMode(SlamMode mode) override;
  /// The IMU or the LiDAR is off in the configuration the runner was built
  /// with: SlamPipeline::setMode() would refuse every switch.
  std::optional<std::string> modeSwitchUnavailable() const override;
  bool isRunning() const { return running_.load(); }

  /// Scans released after the IMU wait without their IMU window complete.
  std::size_t imuWaitTimeouts() const { return imu_wait_timeouts_.load(); }

  /// Scans the sensor input replaced before the loop took them, so far.
  std::size_t droppedScans() const { return dropped_scans_.load(); }

  /// Scans this runner has handed to the pipeline so far.
  std::size_t processedScans() const { return processed_scans_.load(); }

private:
  using Clock = std::chrono::steady_clock;
  /// A scan taken from the sensors and waiting for its IMU window.
  struct HeldScan {
    std::shared_ptr<const Scan> scan; ///< null: none is held
    Clock::time_point since;          ///< when the wait started
  };

  // The steps of the loop, run()'s thread only.

  /// Applies the pending set-mode, then set-pose request, and reports the
  /// superseded ones. Loop thread only; takes the request mutex briefly and
  /// never holds it while calling the pipeline.
  void applyPendingRequests();

  /// Takes the queued camera frames: to the pipeline while running, else
  /// dropped.
  void takeFrames();
  /// Gives the pipeline every queued IMU sample.
  void takeImuSamples(SensorInput &sensors);
  /// Logs the scans dropped since @p reported, and updates it.
  void reportDrops(const SensorInput &sensors, std::size_t &reported);
  /// Holds the next scan that has points, if one is ready.
  bool holdNextScan(SensorInput &sensors, HeldScan &held);
  /// Whether the held scan is to be processed now: the IMU covers it, or it
  /// has waited max_imu_wait (counted and logged).
  bool imuWaitOver(const HeldScan &held);
  /// Takes the queued frames, then calls the save point; false while a Reset
  /// must wait.
  bool passSavePoint();
  /// The seam, the save point, the pending requests, then the scan.
  void processHeldScan(const Scan &scan);

  struct PendingPose {
    std::uint64_t id = 0;
    AlignmentHint hint;
    bool has_z = true;
  };
  struct PendingMode {
    std::uint64_t id = 0;
    SlamMode mode = SlamMode::Mapping;
  };
  /// The superseded ids waiting to be reported, at most this many (the oldest
  /// are dropped: they only ever fed the status's recent list).
  static constexpr std::size_t kMaxSuperseded = 64;
  /// Queues pending request @p id of @p kind, about to be replaced, to be
  /// reported as superseded. request_mutex_ must be held.
  void noteReplaced(std::uint64_t id, RequestKind kind);

  SlamPipeline &pipeline_;
  std::shared_ptr<msensor::ILidar> lidar_;
  std::shared_ptr<msensor::IImu> imu_;
  bool with_imu_;
  bool with_lidar_;
  std::shared_ptr<spdlog::logger> logger_;
  SlamRunnerOptions options_;
  std::atomic<bool> running_{true};
  std::atomic<bool> reset_requested_{false};
  std::atomic<std::size_t> imu_wait_timeouts_{0};
  std::atomic<std::size_t> dropped_scans_{0};
  std::atomic<std::size_t> processed_scans_{0};

  /// Guards the two slots and the superseded list; requests_pending_ lets the
  /// loop skip the lock when there is nothing (set under it, cleared by the
  /// loop when it drains).
  std::mutex request_mutex_;
  std::uint64_t next_request_id_ = 1;
  std::optional<PendingPose> pending_pose_;
  std::optional<PendingMode> pending_mode_;
  std::vector<RequestOutcome> superseded_;
  std::atomic<bool> requests_pending_{false};
};

} // namespace mslam
