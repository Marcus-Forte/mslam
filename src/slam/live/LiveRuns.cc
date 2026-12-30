#include "mslam/slam/live/LiveRuns.hh"

#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/LocalizationMapLoader.hh"
#include "mslam/slam/SensorInput.hh"
#include "mslam/slam/Slam.hh"
#include "mslam/slam/SlamPipeline.hh"
#include "mslam/slam/live/SensorRecording.hh"
#include "mslam/slam/run/RunFolder.hh"

#include <algorithm>
#include <chrono>
#include <ctime>
#include <exception>
#include <filesystem>
#include <fmt/format.h>
#include <iterator>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <utility>

namespace mslam {

namespace {

constexpr const char *kNoRunsFolder =
    "\"runs_folder\" is not set in the configuration";

// The map a run starts with.
struct StartMap {
  std::shared_ptr<IMap> map; ///< what the Slam registers against
  /// A localization start: handed to the pipeline with the map.
  std::optional<LocalizationStart> localization;
};

// A localization start loads the map file and tracks in its frozen fine map;
// mapping starts with an empty one.
StartMap makeStartMap(const SlamConfiguration &config, spdlog::logger &logger) {
  StartMap start;
  if (config.mode == SlamMode::Localization) {
    auto loaded = loadLocalizationMap(config, logger);
    start.map = loaded.start.map.registrationMap();
    start.localization = std::move(loaded.start);
  } else {
    const auto voxel_map = std::make_shared<VoxelHashMap>(
        config.map_parameters.resolution,
        config.map_parameters.max_points_per_voxel);
    voxel_map->setNumAdjacentVoxelSearch(config.map_parameters.search_radius);
    start.map = voxel_map;
  }
  return start;
}

} // namespace

LiveRuns::LiveRuns(SlamConfiguration config, ConfigSource source,
                   RunSource run_source, std::shared_ptr<msensor::ILidar> lidar,
                   std::shared_ptr<msensor::IImu> imu, ISlamOutput &output,
                   std::shared_ptr<spdlog::logger> logger,
                   LiveRunsOptions options)
    : config_(std::move(config)), source_(std::move(source)),
      run_source_(std::move(run_source)), lidar_(std::move(lidar)),
      imu_(std::move(imu)), output_(output), logger_(std::move(logger)),
      options_(std::move(options)) {
  // What cannot work fails now rather than at the first Start.
  if (!config_.runs_folder.empty()) {
    makeFolder({}); // removed at once
    logger_->info("Runs are saved into {}",
                  std::filesystem::absolute(config_.runs_folder).string());
  }
  if (config_.mode == SlamMode::Localization) {
    loadLocalizationMap(config_, *logger_);
  }
  publishNothing();
}

std::unique_ptr<RunWriter>
LiveRuns::makeFolder(const std::string &prefix) const {
  // A '/' would leave runs_folder. A NUL would cut the path, and the search for
  // a free name would never end. Bytes above ASCII are UTF-8 and stay.
  const auto refused = [](unsigned char c) {
    return c == '/' || c < 0x20 || c == 0x7f;
  };
  if (std::ranges::any_of(prefix, refused)) {
    throw std::runtime_error(
        "the folder prefix may not have a '/' or a control character");
  }

  const std::time_t now = std::time(nullptr);
  std::tm local{};
  localtime_r(&now, &local);
  char time[sizeof "2026-12-25_16-43-55"] = {};
  std::strftime(time, sizeof time, "%Y-%m-%d_%H-%M-%S", &local);

  // `_2`, `_3`, ... while the name is taken: a clock can jump back.
  const std::filesystem::path runs_folder = config_.runs_folder;
  const std::string name =
      fmt::format("{}_{}", prefix.empty() ? "scan" : prefix, time);
  std::filesystem::path folder = runs_folder / name;
  std::error_code ignored;
  for (int n = 2; std::filesystem::exists(
           std::filesystem::symlink_status(folder, ignored));
       ++n) {
    folder = runs_folder / fmt::format("{}_{}", name, n);
  }
  return std::make_unique<RunWriter>(folder);
}

// --- Control ---------------------------------------------------------------

void LiveRuns::refuseIfBusy() const {
  if (status_.state == RunState::Running) {
    throw std::runtime_error("a run is going on");
  }
  if (status_.state == RunState::Saving) {
    throw std::runtime_error("the last run is still being saved");
  }
}

// A refused start takes its folder with it: `start` outlives the lock, and an
// empty folder goes with its RunWriter.
void LiveRuns::begin(Start start) {
  const std::lock_guard lock(mutex_);
  refuseIfBusy();
  status_ = {.state = RunState::Running,
             .folder = {},
             .raw_data = start.raw_data,
             .message = {}};
  if (start.folder) {
    status_.folder = start.folder->folder().filename().string();
  } else {
    status_.message = kNoRunsFolder;
  }
  start_ = std::move(start);
}

void LiveRuns::startRunIn(std::unique_ptr<RunWriter> folder) {
  begin({std::move(folder), true});
}

void LiveRuns::startRun(bool raw_data, const std::string &prefix) {
  {
    const std::lock_guard lock(mutex_);
    refuseIfBusy(); // before a folder is made for nothing
  }
  std::unique_ptr<RunWriter> folder;
  if (!config_.runs_folder.empty()) {
    folder = makeFolder(prefix);
  }
  const bool record = raw_data && folder != nullptr;
  begin({std::move(folder), record});
}

void LiveRuns::stopRun() {
  const std::lock_guard lock(mutex_);
  if (status_.state != RunState::Running) {
    return;
  }
  status_.state = RunState::Saving;
  if (runner_ != nullptr) {
    runner_->stop();
  }
}

RunStatus LiveRuns::runStatus() const {
  const std::lock_guard lock(mutex_);
  return status_;
}

std::optional<std::uint64_t> LiveRuns::requestSetPose(const AlignmentHint &hint,
                                                      bool has_z) {
  const std::lock_guard lock(mutex_);
  if (runner_ == nullptr || status_.state != RunState::Running) {
    return std::nullopt;
  }
  return runner_->requestSetPose(hint, has_z);
}

std::optional<std::uint64_t> LiveRuns::requestSetMode(SlamMode mode) {
  const std::lock_guard lock(mutex_);
  if (runner_ == nullptr || status_.state != RunState::Running) {
    return std::nullopt;
  }
  return runner_->requestSetMode(mode);
}

std::optional<std::string> LiveRuns::modeSwitchUnavailable() const {
  if (!config_.with_imu || !config_.with_lidar) {
    return "a mode switch needs both the IMU and the LiDAR (imu and lidar "
           "are not both on in the configuration)";
  }
  return std::nullopt;
}

// --- The SLAM thread -------------------------------------------------------

std::optional<LiveRuns::Start> LiveRuns::takeStart() {
  const std::lock_guard lock(mutex_);
  return std::exchange(start_, std::nullopt);
}

bool LiveRuns::startWaiting() const {
  const std::lock_guard lock(mutex_);
  return start_.has_value();
}

bool LiveRuns::run(const std::atomic<bool> &stop_requested) {
  while (true) {
    // A start that was accepted is run, also when the program is ending.
    if (auto start = takeStart()) {
      runOne(std::move(*start), stop_requested);
    } else if (stop_requested.load()) {
      return !last_save_failed_;
    } else {
      publishRawScans(stop_requested);
    }
  }
}

void LiveRuns::publishNothing() {
  output_.reset();
  // A localization start sends its map on the map stream, never keyframes.
  output_.updateGraphStatus({.strategy = config_.mode == SlamMode::Localization
                                             ? SlamStrategy::Odometry
                                             : config_.strategy});
  output_.updatePose(Pose3D::Zero());
  output_.updateTransformedScan({});
}

void LiveRuns::publishRawScans(const std::atomic<bool> &stop_requested) {
  logger_->info("Stopped: waiting for Start");
  SensorInput sensors(lidar_, nullptr, config_.with_lidar, false,
                      options_.runner.input);
  while (!stop_requested.load() && !startWaiting()) {
    const auto scan = sensors.nextScan();
    if (!scan) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      continue;
    }
    PointCloud points;
    points.reserve(scan->points.size());
    std::ranges::copy_if(scan->points, std::back_inserter(points),
                         [](const Point &point) { return !isMiss(point); });
    output_.updateTransformedScan(std::move(points));
  }
}

void LiveRuns::runOne(Start start, const std::atomic<bool> &stop_requested) {
  const std::filesystem::path folder =
      start.folder ? start.folder->folder() : std::filesystem::path();
  bool saved = false;
  std::string message;
  try {
    message = mapAndSave(start, stop_requested);
    saved = start.folder != nullptr;
    if (!saved) {
      message = kNoRunsFolder;
    }
  } catch (const std::exception &error) {
    message = error.what();
    if (start.folder) {
      logger_->error("Cannot save the run to {}: {}", folder.string(), message);
    } else {
      logger_->error("The run failed: {}", message);
    }
    if (start.raw_data) {
      std::error_code absent;
      const auto bytes =
          std::filesystem::file_size(folder / kRunRecordingFile, absent);
      if (!absent && bytes > 0) {
        message += "; the raw data is in " + folder.filename().string();
      }
    }
  }
  if (start.folder) {
    last_save_failed_ = !saved;
    start.folder.reset(); // removes a folder that nothing was written into
  }
  // Before the status: a Start accepted from here on finds everything clean.
  publishNothing();
  const std::lock_guard lock(mutex_);
  status_.state = saved ? RunState::Saved : RunState::Failed;
  status_.message = std::move(message);
}

void LiveRuns::attach(SlamRunner &runner) {
  const std::lock_guard lock(mutex_);
  runner_ = &runner;
  // Stopped before there was a loop to tell.
  if (status_.state != RunState::Running) {
    runner.stop();
  }
}

void LiveRuns::detach() {
  const std::lock_guard lock(mutex_);
  runner_ = nullptr;
  status_.state = RunState::Saving;
}

std::string LiveRuns::mapAndSave(Start &start,
                                 const std::atomic<bool> &stop_requested) {
  StartMap map = makeStartMap(config_, *logger_);
  Slam slam(logger_, config_, map.map);
  SlamPipeline pipeline(slam, config_, logger_, output_,
                        std::move(map.localization));
  std::shared_ptr<msensor::Subscription<msensor::CameraFrame>> camera;
  if (start.folder && options_.camera) {
    camera = options_.camera();
  }
  std::optional<SensorRecording> recording;
  if (start.raw_data) {
    recording.emplace(start.folder->folder() / kRunRecordingFile, logger_);
  }
  std::size_t lost_frames = 0;
  {
    SlamRunnerOptions options = options_.runner;
    options.camera = camera;
    options.input.sink = recording ? &*recording : nullptr;
    SlamRunner runner(pipeline, lidar_, imu_, config_, logger_,
                      std::move(options));
    attach(runner);
    struct Detach {
      LiveRuns &runs;
      ~Detach() { runs.detach(); }
    } const detach_at_end{*this};
    runner.run(stop_requested);
    // Now: while the back end finishes, the camera goes on filling the queue
    // with frames that are not part of the run.
    lost_frames = camera ? camera->dropped() : 0;
  }
  if (lost_frames > 0) {
    logger_->warn("{} camera frames were lost because the loop was busy; a "
                  "keyframe can lack its image for that reason",
                  lost_frames);
  }
  logger_->info("Trust, whole run: {}", pipeline.trustMonitor().summary());
  if (!start.folder) {
    return {};
  }
  return save(pipeline, recording, lost_frames, *start.folder);
}

std::string LiveRuns::save(SlamPipeline &pipeline,
                           std::optional<SensorRecording> &recording,
                           std::size_t lost_frames, RunWriter &folder) {
  const auto started = std::chrono::steady_clock::now();
  pipeline.finish(); // pose graph: the open keyframe joins, loops close
  std::string missing;
  if (recording) {
    missing = recording->finish();
    if (lost_frames > 0) {
      missing += fmt::format("{}{} camera frames of the raw data were lost "
                             "because the loop was busy",
                             missing.empty() ? "" : "; ", lost_frames);
    }
  }
  const RunData run = collectRun(pipeline, config_, source_, run_source_);
  const RunCounts counts = folder.save(run);
  logger_->info(
      "Saved the run to {}: {} poses, {} map points, {} keyframes, {} loop "
      "closures, {} images, in {:.2f} s",
      folder.folder().string(), counts.poses, counts.map_points,
      counts.keyframes, counts.loop_closures, counts.images,
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started)
          .count());
  if (const auto warning =
          cameraClockWarning(pipeline.keyframeImages().counts())) {
    logger_->warn("{}", *warning);
  }
  return missing;
}

} // namespace mslam
