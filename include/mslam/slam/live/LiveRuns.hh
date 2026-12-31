#pragma once

// The live program's runs (library slam_live): stopped until Start, then a run
// with a folder of its own, saved at Stop.

#include "mslam/config/Configuration.hh"
#include "mslam/config/JsonConfig.hh"
#include "mslam/slam/SlamOutput.hh"
#include "mslam/slam/SlamRunner.hh"
#include "mslam/slam/run/RunWriter.hh"

#include "msensor/interface/IImu.hh"
#include "msensor/interface/ILidar.hh"

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <spdlog/logger.h>
#include <string>

namespace mslam {

class SensorRecording;
class SlamPipeline;

struct LiveRunsOptions {
  /// A new subscription to the camera's frames, for a run that is saved. Null,
  /// or returning null: no camera.
  std::function<std::shared_ptr<msensor::Subscription<msensor::CameraFrame>>()>
      camera;
  /// How each run's loop takes its input. LiveRuns sets `camera` and
  /// `input.sink`.
  SlamRunnerOptions runner;
};

/**
 * @brief Alternates between stopped and running, on the thread of run().
 *
 * Stopped, the raw LiDAR scans are published at the identity pose, without
 * their misses, and there is no map. A run has a map, an estimator and a
 * pipeline of its own, so nothing is carried over from the run before. It is
 * saved into its folder when it ends: at stopRun() or at the program's end.
 *
 * ISlamControl is safe to call from any thread.
 */
class LiveRuns final : public ISlamControl {
public:
  /// Tells @p output that nothing is running.
  /// @param output Must outlive this object.
  /// \throws std::runtime_error if no folder can be made in
  ///         `config.runs_folder`, and as loadLocalizationMap() for a
  ///         localization configuration.
  LiveRuns(SlamConfiguration config, ConfigSource source, RunSource run_source,
           std::shared_ptr<msensor::ILidar> lidar,
           std::shared_ptr<msensor::IImu> imu, ISlamOutput &output,
           std::shared_ptr<spdlog::logger> logger,
           LiveRunsOptions options = {});

  /// The SLAM thread, until @p stop_requested: only an atomic load is done on
  /// it. A run going on then ends and is saved. False if the last run that was
  /// to be saved was not.
  bool run(const std::atomic<bool> &stop_requested);

  /// Starts a run that is saved into @p folder (never null), with the raw
  /// sensor data. Before run().
  void startRunIn(std::unique_ptr<RunWriter> folder);

  /// A new run, in a new folder of `runs_folder` named <prefix>_<local time>,
  /// "scan" for an empty @p prefix. Without `runs_folder` the run has no folder
  /// and is not saved.
  /// \throws std::runtime_error while a run is going on or being saved, if
  ///         @p prefix has a '/' or a control character, or if the folder
  ///         cannot be made.
  void startRun(bool raw_data, const std::string &prefix) override;
  void stopRun() override;
  RunStatus runStatus() const override;
  std::optional<std::uint64_t> requestSetPose(const AlignmentHint &hint,
                                              bool has_z) override;
  std::optional<std::uint64_t> requestSetMode(SlamMode mode) override;
  std::optional<std::string> modeSwitchUnavailable() const override;

private:
  /// A run that was asked for.
  struct Start {
    std::unique_ptr<RunWriter> folder; ///< null: the run is not saved
    bool raw_data = false;
  };

  /// A new folder of `runs_folder`, named and refused as told at startRun().
  std::unique_ptr<RunWriter> makeFolder(const std::string &prefix) const;
  /// \throws std::runtime_error while a run is going on or being saved. With
  /// the lock held.
  void refuseIfBusy() const;
  /// Takes @p start as the run going on, or throws as refuseIfBusy().
  void begin(Start start);
  std::optional<Start> takeStart();
  bool startWaiting() const;

  // The thread of run(), and the constructor before it.

  /// Tells the output that nothing is running: no map, the identity pose, an
  /// empty scan and the strategy the next run publishes.
  void publishNothing();
  /// The stopped state, until a start or @p stop_requested.
  void publishRawScans(const std::atomic<bool> &stop_requested);
  /// One run, from its start to its status.
  void runOne(Start start, const std::atomic<bool> &stop_requested);
  /// Maps until the run is stopped, then saves it. Returns what is missing in
  /// the folder, empty if nothing.
  std::string mapAndSave(Start &start, const std::atomic<bool> &stop_requested);
  /// Finishes a run that has ended and writes it into @p folder. Returns as
  /// mapAndSave().
  std::string save(SlamPipeline &pipeline,
                   std::optional<SensorRecording> &recording,
                   std::size_t lost_frames, RunWriter &folder);
  void attach(SlamRunner &runner);
  void detach();

  const SlamConfiguration config_;
  const ConfigSource source_;
  const RunSource run_source_;
  std::shared_ptr<msensor::ILidar> lidar_;
  std::shared_ptr<msensor::IImu> imu_;
  ISlamOutput &output_;
  std::shared_ptr<spdlog::logger> logger_;
  const LiveRunsOptions options_;
  bool last_save_failed_ = false; ///< run()'s thread

  /// Never held during file work or a call into the pipeline.
  mutable std::mutex mutex_;
  RunStatus status_;
  std::optional<Start> start_;   ///< accepted, not taken yet
  SlamRunner *runner_ = nullptr; ///< of the run going on
};

} // namespace mslam
