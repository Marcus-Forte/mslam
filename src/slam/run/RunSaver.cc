#include "mslam/slam/run/RunSaver.hh"

#include "mslam/slam/SlamPipeline.hh"

#include <exception>
#include <spdlog/fmt/fmt.h>
#include <utility>

namespace mslam {

namespace {

double millisecondsSince(std::chrono::steady_clock::time_point start) {
  return std::chrono::duration<double, std::milli>(
             std::chrono::steady_clock::now() - start)
      .count();
}

std::string savedRunLine(const std::filesystem::path &folder,
                         const RunCounts &counts, double seconds) {
  return fmt::format("Saved the run to {}: {} poses, {} map points, {} "
                     "keyframes, {} loop closures, {} images, in {:.2f} s",
                     folder.string(), counts.poses, counts.map_points,
                     counts.keyframes, counts.loop_closures, counts.images,
                     seconds);
}

} // namespace

RunSaver::RunSaver(SlamConfiguration config, ConfigSource source,
                   RunSource run_source, std::shared_ptr<spdlog::logger> logger)
    : config_(std::move(config)), source_(std::move(source)),
      run_source_(std::move(run_source)), logger_(std::move(logger)),
      thread_([this] { writeLoop(); }) {}

RunSaver::~RunSaver() {
  {
    const std::lock_guard lock(mutex_);
    stop_ = true;
  }
  changed_.notify_all();
  thread_.join();
  if (state_.load() == State::Wanted) {
    logger_->warn("The run was not saved to {}: the save was not taken",
                  writer_->folder().string());
  }
}

bool RunSaver::request(std::unique_ptr<RunWriter> writer) {
  const std::lock_guard lock(mutex_);
  if (state_.load() != State::Idle) {
    return false; // the writer removes its empty folder, after the unlock
  }
  status_ = {.state = SaveState::Saving,
             .folder = writer->folder().filename().string(),
             .error = {}};
  writer_ = std::move(writer);
  state_.store(State::Wanted);
  return true;
}

bool RunSaver::poll(const SlamPipeline &pipeline) {
  if (state_.load() != State::Wanted) {
    return true;
  }
  Job job;
  job.start = std::chrono::steady_clock::now();
  try {
    job.run = collectRun(pipeline, config_, source_, run_source_);
    if (!job.run) {
      return false;
    }
    job.camera_warning = cameraClockWarning(pipeline.keyframeImages().counts());
  } catch (const std::exception &error) {
    job.run.reset();
    job.error = error.what();
  }
  job.copy_ms = millisecondsSince(job.start);
  {
    // Also after a failure: the folder is the writer thread's to remove.
    const std::lock_guard lock(mutex_);
    job.writer = std::move(writer_);
    job_ = std::move(job);
    state_.store(State::Writing);
  }
  changed_.notify_all();
  return true;
}

std::optional<SaveOutcome> RunSaver::wait() {
  std::unique_lock lock(mutex_);
  changed_.wait(lock, [this] { return state_.load() != State::Writing; });
  return outcome_;
}

SaveStatus RunSaver::status() const {
  const std::lock_guard lock(mutex_);
  return status_;
}

void RunSaver::writeLoop() {
  std::unique_lock lock(mutex_);
  while (true) {
    changed_.wait(lock, [this] { return stop_ || job_; });
    if (!job_) {
      return; // a save taken is written, also while stopping
    }
    std::optional<Job> job = std::exchange(job_, std::nullopt);
    lock.unlock();
    SaveOutcome outcome = write(*job);
    job.reset(); // the run and the writer are freed here, outside the lock
    lock.lock();
    status_.state =
        outcome.error.empty() ? SaveState::Saved : SaveState::Failed;
    status_.error = outcome.error;
    outcome_ = std::move(outcome);
    state_.store(State::Idle);
    changed_.notify_all();
  }
}

SaveOutcome RunSaver::write(Job &job) {
  SaveOutcome outcome{.folder = job.writer->folder(),
                      .counts = {},
                      .error = std::move(job.error),
                      .copy_ms = job.copy_ms};
  const std::string folder = outcome.folder.string();
  if (job.run) {
    try {
      logger_->info("Saving the run to {}: {} poses, copied in {:.1f} ms",
                    folder, job.run->trajectory.size(), job.copy_ms);
      if (job.camera_warning) {
        logger_->warn("{}", *job.camera_warning);
      }
      outcome.counts = job.writer->save(*job.run);
      logger_->info("{}", savedRunLine(outcome.folder, outcome.counts,
                                       millisecondsSince(job.start) / 1e3));
      return outcome;
    } catch (const std::exception &error) {
      outcome.error = error.what();
    }
  }
  logger_->error("Cannot save the run to {}: {}", folder, outcome.error);
  return outcome;
}

} // namespace mslam
