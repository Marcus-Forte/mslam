// Deterministic offline replay benchmark, not registered with CTest.
//
// Reads a .pbscan recording synchronously and feeds it to the same SlamPipeline
// the live SlamRunner uses, as fast as possible and with logging off. The
// result is reproducible run to run, unlike the timer-driven integration test,
// so it compares builds: the final pose must match to the digit for a pure
// refactor. Nothing here may depend on the wall clock but the printed times,
// and bench_threads.py and localization_truth.py parse the output.
//
// Synopsis: the usage text in bench_slam_options.hh. Options and output:
// readme, "Benchmark" and the two sections below it ("`bench_slam` options",
// "`bench_slam` in localization, with mode switches and with the pose graph"),
// "Trajectory export (TUM)" and "Trust in the pose".
#include "PipelineReplay.hh"
#include "bench_slam_options.hh"
#include "bench_slam_report.hh"
#include "mslam/config/JsonConfig.hh"
#include "mslam/slam/LocalizationMapLoader.hh"
#include "mslam/slam/MapProvenance.hh"
#include "mslam/slam/PointCloudIO.hh"
#include "mslam/slam/Slam.hh"
#include "mslam/slam/SlamPipeline.hh"
#include "mslam/slam/TumTrajectory.hh"
#include "mslam/slam/run/RunFolder.hh"
#include "mslam/slam/run/RunSaver.hh"
#include "mslam/slam/run/RunWriter.hh"
#include "mslam/utils/FileHash.hh"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <fstream>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
using mslam::bench::ModeSwitch;
using mslam::bench::SlamBenchOptions;
using mslam::bench::toMs;

/// The run's output: the published map increments, in order (only with
/// --save-map; what the history of MapStream holds). The chunks are moved or
/// shared in, so the per-scan cost does not depend on the map size.
class BenchOutput final : public mslam::replay::SilentOutput {
public:
  explicit BenchOutput(bool collect_map) : collect_map_(collect_map) {}

  void updateMapIncrement(mslam::PointCloud increment) override {
    if (collect_map_) {
      chunks_.push_back(
          std::make_shared<const mslam::PointCloud>(std::move(increment)));
    }
  }
  void updateMapIncrement(
      std::shared_ptr<const mslam::PointCloud> increment) override {
    if (collect_map_) {
      chunks_.push_back(std::move(increment));
    }
  }
  void reset() override { chunks_.clear(); }

  std::span<const std::shared_ptr<const mslam::PointCloud>> chunks() const {
    return chunks_;
  }

private:
  bool collect_map_;
  std::vector<std::shared_ptr<const mslam::PointCloud>> chunks_;
};

/// The map a run starts from. A localization start tracks in the frozen fine
/// map of the loaded file.
struct StartMap {
  std::optional<mslam::LocalizationStart> localization;
  std::shared_ptr<mslam::IMap> registration_map;
};

StartMap loadStartMap(const mslam::SlamConfiguration &config,
                      spdlog::logger &logger) {
  StartMap start;
  if (config.mode == mslam::SlamMode::Localization) {
    start.localization = mslam::loadLocalizationMap(config, logger).start;
    start.registration_map = start.localization->map.registrationMap();
  } else {
    start.registration_map = mslam::replay::makeMappingMap(config);
  }
  return start;
}

/// The pose the output shows: the map pose (with the pose graph the odom pose
/// corrected by T_map_odom).
Eigen::Affine3d publishedPose(const mslam::SlamPipeline &pipeline,
                              const mslam::Slam &slam) {
  return Eigen::Affine3d(pipeline.mapFromOdom() * slam.getTransform());
}

/// --save-run-at: the saves of one repetition, taken through a RunSaver. The
/// folders are made at once, so that a bad path fails before a long run.
class TimedSaves {
public:
  TimedSaves(const std::vector<mslam::bench::SaveAt> &saves,
             const mslam::SlamConfiguration &config,
             const mslam::ConfigSource &source,
             const mslam::RunSource &recording,
             std::shared_ptr<spdlog::logger> logger)
      : saves_(saves), saver_(config, source, recording, std::move(logger)) {
    for (const auto &save : saves_) {
      writers_.push_back(std::make_unique<mslam::RunWriter>(save.folder));
    }
  }

  /// Takes the save due before scan @p scan, if any, and leaves it being
  /// written.
  void before(std::size_t scan, const mslam::SlamPipeline &pipeline) {
    if (next_ == saves_.size() || saves_[next_].scan != scan) {
      return;
    }
    report(); // one save at a time
    saver_.request(std::move(writers_[next_++]));
    writing_ = scan;
    while (!saver_.poll(pipeline)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  /// After the replay: the last line, and the scans it did not reach. False if
  /// a save failed.
  bool finish() {
    report();
    for (std::size_t i = next_; i < saves_.size(); ++i) {
      std::fprintf(stderr,
                   "warning: the recording does not reach scan %zu: %s is not "
                   "saved\n",
                   saves_[i].scan, saves_[i].folder.c_str());
    }
    writers_.clear();
    return !failed_;
  }

private:
  /// Waits for the save being written and prints its line.
  void report() {
    if (!writing_) {
      return;
    }
    const mslam::SaveOutcome outcome = saver_.wait().value();
    if (!outcome.error.empty()) {
      std::fprintf(stderr, "error: cannot save the run at %zu: %s\n", *writing_,
                   outcome.error.c_str());
      failed_ = true;
    } else {
      const mslam::RunCounts &counts = outcome.counts;
      std::printf("run at %zu: %s poses=%zu map_points=%zu keyframes=%zu "
                  "loop_closures=%zu images=%zu copy_ms=%.2f\n",
                  *writing_, outcome.folder.c_str(), counts.poses,
                  counts.map_points, counts.keyframes, counts.loop_closures,
                  counts.images, outcome.copy_ms);
    }
    writing_.reset();
  }

  const std::vector<mslam::bench::SaveAt> &saves_;
  std::vector<std::unique_ptr<mslam::RunWriter>> writers_;
  mslam::RunSaver saver_;
  std::size_t next_ = 0;
  std::optional<std::size_t> writing_; ///< the scan of the save not reported
  bool failed_ = false;
};

/// One repetition: an estimator and a pipeline of its own, the recording
/// replayed through them, and what that collected.
class Repetition {
public:
  /// Loads the start map, so before the timer and once per run: the pipeline
  /// takes the map.
  Repetition(const mslam::SlamConfiguration &config,
             const std::shared_ptr<spdlog::logger> &logger,
             const SlamBenchOptions &options, TimedSaves *saves)
      : options_(options), saves_(saves), start_(loadStartMap(config, *logger)),
        slam_(logger, config, start_.registration_map),
        output_(options.save_map_path.has_value()),
        pipeline_(slam_, config, logger, output_,
                  std::move(start_.localization)) {}

  /// Replays the whole recording, timed, with the switches of --switch and the
  /// saves of --save-run-at.
  void play() {
    const auto wall_start = Clock::now();
    mslam::replay::replayThroughPipeline(
        pipeline_, options_.recording_path,
        [this](const mslam::Scan &scan) {
          process(scan);
          return true;
        },
        options_.save_run_path.has_value() || !options_.saves.empty());
    total_ms_ = toMs(std::chrono::duration_cast<std::chrono::nanoseconds>(
        Clock::now() - wall_start));
  }

  const mslam::Slam &slam() const { return slam_; }
  const mslam::SlamPipeline &pipeline() const { return pipeline_; }
  const BenchOutput &output() const { return output_; }
  double totalMs() const { return total_ms_; }
  /// The CSV rows, one per registered scan (with --trajectory): buffered so
  /// that only the last run's reach the file.
  const std::string &trajectoryRows() const { return trajectory_rows_; }

private:
  void process(const mslam::Scan &scan) {
    if (saves_ != nullptr) {
      saves_->before(processed_ + 1, pipeline_);
    }
    applySwitches();
    // The seed scans are inserted at the identity pose, not registered: the
    // state after them is no pose of theirs, so they get no row. In
    // localization the row is the pipeline's call: a scan that was registered
    // and ended in Tracking or Lost.
    const bool seed = pipeline_.seeding();
    pipeline_.processSyncedScan(scan);
    ++processed_;
    const bool has_row =
        pipeline_.localizer() != nullptr ? pipeline_.lastScanTracked() : !seed;
    if (options_.trajectory_path && has_row) {
      mslam::bench::appendTrajectoryRow(
          trajectory_rows_, scan.header.timestamp, slam_,
          pipeline_.trustMonitor().poorlyConstrained());
    }
  }

  void applySwitches() {
    const auto &switches = options_.switches;
    while (next_switch_ < switches.size() &&
           switches[next_switch_].scan == processed_ + 1) {
      const ModeSwitch &request = switches[next_switch_++];
      const Eigen::Affine3d before = publishedPose(pipeline_, slam_);
      const mslam::ModeChange change = pipeline_.setMode(request.mode);
      mslam::bench::printSwitch(request, change, before,
                                publishedPose(pipeline_, slam_));
    }
  }

  const SlamBenchOptions &options_;
  TimedSaves *saves_; ///< null: none in this repetition
  StartMap start_;
  mslam::Slam slam_;
  BenchOutput output_;
  mslam::SlamPipeline pipeline_;
  std::string trajectory_rows_;
  std::size_t next_switch_ = 0;
  std::size_t processed_ = 0;
  double total_ms_ = 0.0;
};

/// The lines of one run, in the order the scripts expect them.
void printRun(int run, const Repetition &repetition,
              const mslam::SlamConfiguration &config, bool switched) {
  const mslam::Slam &slam = repetition.slam();
  const mslam::SlamPipeline &pipeline = repetition.pipeline();
  mslam::bench::printRunLine(run, pipeline.timings(), repetition.totalMs(),
                             slam.getPose());
  mslam::bench::printRegistration(slam.registrationStats());
  mslam::bench::printSync(pipeline.syncStats());
  mslam::bench::printDeskew(pipeline.preprocessStats(),
                            config.preprocessor.deskew_translation);
  mslam::bench::printSplitsAndTrust(pipeline, slam);

  if (pipeline.localizer() != nullptr) {
    mslam::bench::printLocalization(pipeline, config);
  }
  // Only for a run that localized (a localization start or any --switch), so
  // the stdout of a mapping run stays what it was.
  if (pipeline.localizer() != nullptr || switched) {
    mslam::bench::printNormalCache(slam.normalCacheStatistics());
  }
  if (switched) {
    mslam::bench::printModes(pipeline);
  }
  if (const auto graph = pipeline.backendResult()) {
    mslam::bench::printPoseGraph(*graph, pipeline, slam,
                                 config.pose_graph.mini_map_voxel_size);
  }
}

/// The files of the last run. They are opened before the first one, so that a
/// bad path fails before a long run.
struct OutputFiles {
  std::ofstream map;
  std::ofstream trajectory;
  std::ofstream tum;
  std::optional<mslam::RunWriter> run;
};

std::ofstream openForWriting(const std::string &path,
                             std::ios::openmode mode = std::ios::trunc) {
  std::ofstream file(path, mode);
  if (!file) {
    throw std::runtime_error("cannot open " + path + " for writing");
  }
  return file;
}

/// --tum: the trajectory file and, with the pose graph, the `seams:` line.
void writeTum(const SlamBenchOptions &options,
              const mslam::SlamConfiguration &config,
              const Repetition &repetition, std::ofstream &file) {
  const mslam::SlamPipeline &pipeline = repetition.pipeline();
  const std::string &path = *options.tum_path;
  const auto graph = pipeline.backendResult();
  const auto rows =
      mslam::resolveTrajectory(pipeline.scanRecords(), graph.get());
  mslam::writeTrajectoryFile(
      file, path,
      mslam::describeTumExport(config, options.config_path, pipeline), rows);
  std::printf("tum: %s rows=%zu\n", path.c_str(), rows.size());
  if (graph) {
    mslam::bench::printSeams(pipeline.scanRecords(), rows);
  }
}

/// --trajectory: the header and the rows of the run.
void writeTrajectory(const std::string &path, const std::string &rows,
                     std::ofstream &file) {
  file << mslam::bench::k_trajectory_header << rows;
  file.close();
  if (!file) {
    throw std::runtime_error("writing " + path + " failed");
  }
  std::printf(
      "trajectory: %s rows=%zu\n", path.c_str(),
      static_cast<std::size_t>(std::count(rows.begin(), rows.end(), '\n')));
}

/// --save-map: every published increment, concatenated.
void writeMap(const SlamBenchOptions &options,
              const mslam::SlamConfiguration &config,
              const Repetition &repetition, std::ofstream &file) {
  const std::string &path = *options.save_map_path;
  const auto chunks = repetition.output().chunks();
  std::size_t points = 0;
  for (const auto &chunk : chunks) {
    points += chunk->size();
  }
  const auto bytes = mslam::writeMapFile(
      file, path, chunks,
      mslam::mapProvenanceComments(
          mslam::startConfiguration(config, repetition.pipeline()),
          options.recording_path, options.config_path));
  std::printf("map: %s points=%zu size=%ju bytes\n", path.c_str(), points,
              static_cast<std::uintmax_t>(bytes));
}

/// --save-run: the whole run as one folder.
void saveRun(const mslam::SlamConfiguration &config,
             const mslam::ConfigSource &source,
             const mslam::RunSource &recording, const Repetition &repetition,
             mslam::RunWriter &writer) {
  // After finish() the back end is never behind.
  const mslam::RunData run =
      mslam::collectRun(repetition.pipeline(), config, source, recording)
          .value();
  if (const auto warning = mslam::cameraClockWarning(
          repetition.pipeline().keyframeImages().counts())) {
    std::fprintf(stderr, "warning: %s\n", warning->c_str());
  }
  const mslam::RunCounts counts = writer.save(run);
  std::printf("run: %s poses=%zu map_points=%zu keyframes=%zu "
              "loop_closures=%zu images=%zu\n",
              writer.folder().c_str(), counts.poses, counts.map_points,
              counts.keyframes, counts.loop_closures, counts.images);
}

int runBench(const SlamBenchOptions &options) {
  const auto [config, source] = mslam::bench::configure(options);
  // Refuse a run that cannot be exported before any file is opened: opening
  // truncates.
  const auto refuseExport = [&config](const char *option) {
    if (const auto refusal = mslam::tumExportRefusal(config)) {
      throw std::runtime_error(std::string(option) + ": " + *refusal);
    }
  };
  if (options.tum_path) {
    refuseExport("--tum");
  }
  for (const auto *file :
       {&options.save_map_path, &options.tum_path, &options.trajectory_path}) {
    if (*file) {
      mslam::refuseToOverwriteRunFile(**file);
    }
  }
  if (options.save_map_path) {
    mslam::refuseToOverwriteLoadedMap(*options.save_map_path, config);
  }
  OutputFiles files;
  mslam::RunSource recording{
      .live = false, .name = options.recording_path, .hash = {}};
  if (options.save_run_path || !options.saves.empty()) {
    refuseExport(options.save_run_path ? "--save-run" : "--save-run-at");
    mslam::checkConfigSource(config, source);
    recording.hash = mslam::fnv1a64HexOfFile(options.recording_path);
  }
  if (options.save_run_path) {
    files.run.emplace(*options.save_run_path);
  }
  if (options.save_map_path) {
    files.map = openForWriting(*options.save_map_path,
                               std::ios::binary | std::ios::trunc);
  }
  if (options.trajectory_path) {
    files.trajectory = openForWriting(*options.trajectory_path);
  }
  if (options.tum_path) {
    files.tum = openForWriting(*options.tum_path);
  }

  auto logger = spdlog::default_logger();
  logger->set_level(options.log_level.value_or(spdlog::level::off));
  std::optional<TimedSaves> saves;
  if (!options.saves.empty()) {
    saves.emplace(options.saves, config, source, recording, logger);
  }
  bool saved = true;

  for (int run = 0; run < options.repeats; ++run) {
    const bool last = run == options.repeats - 1;
    Repetition repetition(config, logger, options,
                          last && saves ? &*saves : nullptr);
    repetition.play();
    if (last && saves) {
      saved = saves->finish();
    }
    printRun(run, repetition, config, !options.switches.empty());
    if (!last) {
      continue;
    }
    if (options.tum_path) {
      writeTum(options, config, repetition, files.tum);
    }
    if (options.trajectory_path) {
      writeTrajectory(*options.trajectory_path, repetition.trajectoryRows(),
                      files.trajectory);
    }
    if (options.save_map_path) {
      writeMap(options, config, repetition, files.map);
    }
    if (files.run) {
      saveRun(config, source, recording, repetition, *files.run);
    }
  }
  return saved ? 0 : 1;
}

} // namespace

int main(int argc, char **argv) {
  // An error the map loader or the pipeline raises is printed like the other
  // errors instead of aborting.
  try {
    const auto options = mslam::bench::parseOptions(argc, argv);
    if (!options) {
      return mslam::bench::usage(argv[0]);
    }
    return runBench(*options);
  } catch (const std::exception &error) {
    std::fprintf(stderr, "error: %s\n", error.what());
    return 1;
  }
}
