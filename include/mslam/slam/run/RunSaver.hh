#pragma once

// Saving a run while it goes on (library slam_run): the SLAM thread copies what
// there is between two scans, and a thread of the saver writes it.

#include "mslam/config/Configuration.hh"
#include "mslam/config/JsonConfig.hh"
#include "mslam/slam/RunSaving.hh"
#include "mslam/slam/run/RunWriter.hh"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <spdlog/logger.h>
#include <string>
#include <thread>

namespace mslam {

/// How a save ended.
struct SaveOutcome {
  std::filesystem::path folder;
  RunCounts counts;
  std::string error;    ///< empty: saved
  double copy_ms = 0.0; ///< what the SLAM thread took to copy the run
};

/// Saves a run while it goes on, one save at a time. A save is under way from
/// request() until its files are written or it failed. It never changes the
/// run, and the SLAM thread touches no file and waits for nothing.
class RunSaver {
public:
  RunSaver(SlamConfiguration config, ConfigSource source, RunSource run_source,
           std::shared_ptr<spdlog::logger> logger);
  /// Ends the save being written; drops one not taken yet, with a warning.
  ~RunSaver();
  RunSaver(const RunSaver &) = delete;
  RunSaver &operator=(const RunSaver &) = delete;

  /// Wants the run saved into @p writer's folder (never null). Any thread.
  /// False, and nothing wanted, while a save is under way: the writer is then
  /// destroyed, which removes its still empty folder. A save not taken by the
  /// end of the saver is dropped; poll() after SlamPipeline::finish() always
  /// takes it.
  bool request(std::unique_ptr<RunWriter> writer);

  /// SLAM thread, between two scans: takes a wanted save of @p pipeline. False
  /// only if it could not be taken yet because the back end is behind; it stays
  /// wanted. A failure is the save's outcome: nothing is thrown.
  bool poll(const SlamPipeline &pipeline);

  /// Waits until nothing is being written (not for a save not taken yet) and
  /// tells how the last one ended; nullopt before the first.
  std::optional<SaveOutcome> wait();

  /// Any thread. The last save requested; never waits for one.
  SaveStatus status() const;

private:
  enum class State {
    Idle,
    Wanted, ///< requested, not taken yet: writer_ is set
    Writing ///< taken: the writer thread has it
  };

  /// A save taken, for the writer thread.
  struct Job {
    std::unique_ptr<RunWriter> writer;
    std::optional<RunData> run; ///< none: the copy failed with `error`
    std::optional<std::string> camera_warning;
    std::string error;
    std::chrono::steady_clock::time_point start;
    double copy_ms = 0.0;
  };

  void writeLoop();
  SaveOutcome write(Job &job);

  const SlamConfiguration config_;
  const ConfigSource source_;
  const RunSource run_source_;
  std::shared_ptr<spdlog::logger> logger_;

  /// Never held during file work or a copy.
  mutable std::mutex mutex_;
  std::condition_variable changed_;
  /// Changed under the lock; atomic so that poll() can skip it.
  std::atomic<State> state_{State::Idle};
  std::unique_ptr<RunWriter> writer_; ///< of the wanted save
  bool stop_ = false;
  std::optional<Job> job_;
  std::optional<SaveOutcome> outcome_;
  SaveStatus status_;
  std::thread thread_; ///< last: it uses the members above
};

} // namespace mslam
