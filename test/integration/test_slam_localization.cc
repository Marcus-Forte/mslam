// End-to-end localization (docs/localization_history.md, Step 4e): a map built
// by the pipeline inside the test is frozen and the recording is localized in
// it, through the same SlamPipeline that bench_slam and the live loop drive.
//
// Three suites, one CTest entry each (their tests share the replays):
//
//  - SlamLocalization: `living_room_garden` localized in its own map (the pose
//    graph's published map, as `bench_slam --save-map` would write it, kept as
//    clouds in memory): no Lost scan, the deviation from the mapping rows, the
//    map never written, 1 and 4 threads and the live loop bit for bit, one
//    transformed scan per scan, a hint inside the basin and one far outside.
//  - SlamLocalizationSwitch: the runtime switch (mapping, localization,
//    mapping) with the odometry and the pose-graph strategy.
//  - SlamLocalizationCrossSession: the `full-house` map with the other two
//    recordings of that house.
//
// Every suite skips when a recording is missing (they are untracked).
//
// The accuracy of a localization against the map is not asserted: the map is
// the same session's own, so the first window is the map's keyframe 0 and the
// mapping rows are an equally plausible trajectory, not the truth. What is
// asserted is the plumbing (no Lost scan, nothing written, no thread or loop
// difference) and bounds measured against the mapping rows, see the comments.

#include "ReplayHarness.hh"
#include "msensor/conversions/lidar_imu_conversions.hh"
#include "msensor/recorder/scan_player.hh"
#include "mslam/config/JsonConfig.hh"
#include "mslam/map/LocalizationMap.hh"
#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/ScanTrajectory.hh"
#include "mslam/slam/Slam.hh"
#include "mslam/slam/SlamOutput.hh"
#include "mslam/slam/SlamPipeline.hh"
#include "mslam/slam/Transform.hh"
#include "mslam/slam/localization/InitialAligner.hh"
#include "mslam/slam/localization/Localizer.hh"
#include "mslam/utils/Parallel.hh"

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <functional>
#include <initializer_list>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace {

using mslam::integration::runLiveLoop;

const std::filesystem::path &sourceDir() {
  static const std::filesystem::path dir{MSLAM_SOURCE_DIR};
  return dir;
}

std::filesystem::path recordingPath(const std::string &name) {
  return sourceDir() / "test/data" / (name + ".pbscan");
}

bool hasRecordings(std::initializer_list<const char *> names) {
  return std::all_of(names.begin(), names.end(), [](const char *name) {
    return std::filesystem::exists(recordingPath(name));
  });
}

mslam::SlamConfiguration loadConfig(const std::string &name) {
  mslam::JsonConfig json(sourceDir() / "test/integration" / name);
  json.load();
  return json.getConfig();
}

std::shared_ptr<spdlog::logger> quietLogger() {
  auto logger = spdlog::default_logger();
  logger->set_level(spdlog::level::off);
  return logger;
}

/// What the pipeline published, as a viewer would see it: the map (a clear or a
/// reset drops it, as `bench_slam --save-map` does), one counter per call, the
/// last pose. The calls come from one thread at a time (the loop's or the
/// test's), the reads after it ended.
class SuiteOutput final : public mslam::ISlamOutput {
public:
  void updatePose(const mslam::Pose3D &pose) override {
    std::lock_guard lock(mutex_);
    last_pose_ = pose;
    ++pose_updates_;
  }
  void updateTransformedScan(mslam::PointCloud) override {
    transformed_scans_.fetch_add(1);
  }
  void updateMapIncrement(mslam::PointCloud increment) override {
    updateMapIncrement(
        std::make_shared<const mslam::PointCloud>(std::move(increment)));
  }
  void updateMapIncrement(
      std::shared_ptr<const mslam::PointCloud> increment) override {
    std::lock_guard lock(mutex_);
    ++increments_;
    if (!increment->empty()) {
      chunks_.push_back(std::move(increment));
    }
  }
  void updateMode(mslam::SlamMode mode) override {
    std::lock_guard lock(mutex_);
    modes_.push_back(mode);
  }
  void reset() override {
    std::lock_guard lock(mutex_);
    chunks_.clear();
    ++resets_;
  }
  void clearMap() override {
    std::lock_guard lock(mutex_);
    chunks_.clear();
    ++clears_;
  }
  void resetKeyframes() override {
    std::lock_guard lock(mutex_);
    ++keyframe_resets_;
  }
  void
  updateLocalizationStatus(const mslam::LocalizationStatus &status) override {
    std::lock_guard lock(mutex_);
    status_ = status;
    ++status_updates_;
  }

  std::size_t transformedScans() const { return transformed_scans_.load(); }

  mutable std::mutex mutex_;
  mslam::Pose3D last_pose_ = mslam::Pose3D::Zero();
  std::size_t pose_updates_ = 0;
  std::size_t increments_ = 0;
  std::size_t resets_ = 0;
  std::size_t clears_ = 0;
  std::size_t keyframe_resets_ = 0;
  std::size_t status_updates_ = 0;
  mslam::LocalizationStatus status_; ///< the last one
  std::vector<mslam::SlamMode> modes_;
  /// The published map, in order: the non-empty increments since the last
  /// clear or reset.
  std::vector<std::shared_ptr<const mslam::PointCloud>> chunks_;

private:
  std::atomic<std::size_t> transformed_scans_{0};
};

/// The map a localization start freezes, as one cloud (what a PLY file would
/// hold).
using MapCloud = std::shared_ptr<const mslam::PointCloud>;

MapCloud concatenate(const SuiteOutput &output) {
  auto all = std::make_shared<mslam::PointCloud>();
  for (const auto &chunk : output.chunks_) {
    all->insert(all->end(), chunk->begin(), chunk->end());
  }
  return all;
}

struct SwitchRequest {
  std::size_t scan = 0; ///< 1-based processed scan the switch comes before
  mslam::SlamMode mode = mslam::SlamMode::Mapping;
};

struct ReplayOptions {
  int threads = 1;
  /// A localization start in this map (the config's mode is overridden).
  MapCloud map;
  /// The config's `localization.initial_pose`, overridden.
  std::optional<mslam::InitialPose> hint;
  std::vector<SwitchRequest> switches;
  /// Pose graph: drain the back end with finish() right before a switch to
  /// localization, to measure what the drain moves.
  bool finish_before_localization = false;
  /// Stop after this many scans (0: the whole recording).
  std::size_t max_scans = 0;
};

/// One switch as it happened.
struct SwitchRecord {
  std::size_t scan = 0;
  mslam::SlamMode mode = mslam::SlamMode::Mapping;
  mslam::ModeChange change;
  /// The published pose (map frame) before and after the call; for the drain
  /// variant also right after finish() and before the switch.
  mslam::Pose3D before = mslam::Pose3D::Zero();
  mslam::Pose3D after = mslam::Pose3D::Zero();
  mslam::Pose3D drained = mslam::Pose3D::Zero();
  /// Switch to mapping: points of the frozen map, how many of them are not in
  /// the unfrozen map right after the switch, and the unfrozen map's size.
  std::size_t frozen_points = 0;
  std::size_t frozen_missing = 0;
  std::size_t map_points_after = 0;
};

/// What one replay ended with and what it observed on the way.
struct Outcome {
  std::size_t scans = 0;
  std::vector<mslam::StampedPose> rows; ///< resolveTrajectory of the records
  mslam::Pose3D final_pose = mslam::Pose3D::Zero(); ///< map frame
  Eigen::Affine3d final_transform = Eigen::Affine3d::Identity();
  std::size_t transformed_scans = 0;
  std::size_t increments = 0;
  std::size_t resets = 0;
  std::size_t clears = 0;
  std::size_t keyframe_resets = 0;
  std::vector<mslam::SlamMode> modes;
  MapCloud published; ///< the published map at the end
  std::vector<mslam::StampedPose> window_rows;
  // Localization (present when the pipeline ended in it):
  bool localized = false;
  mslam::LocalizationState state = mslam::LocalizationState::Initializing;
  mslam::LocalizerCounters counters;
  std::optional<std::size_t> accepted_scan;
  std::optional<std::size_t> confirmed_scan;
  std::size_t initial_chunks = 0; ///< chunks published by a localization start
  std::optional<std::uint64_t> version_at_start;
  std::optional<std::uint64_t> version_at_end;
  /// Every observation of the frozen map's content version, while localizing,
  /// equals the first one.
  bool version_constant = true;
  /// Per scan: -1 in mapping, else the Localizer's state after the scan.
  std::vector<int> states;
  std::optional<std::size_t> first_lost_scan; ///< 1-based
  std::vector<SwitchRecord> switches;
  std::vector<mslam::SlamMode> segment_modes;
  std::vector<std::optional<std::int64_t>> segment_starts;
  std::size_t map_points = 0; ///< of the registration map, at the end
};

mslam::Pose3D publishedPose(const mslam::SlamPipeline &pipeline,
                            const mslam::Slam &slam) {
  const Eigen::Affine3d map = pipeline.mapFromOdom() * slam.getTransform();
  const Eigen::Matrix3d rotation = map.linear();
  const Eigen::Vector3d position = map.translation();
  const Eigen::Vector3d euler = mslam::rotationToEuler(rotation);
  mslam::Pose3D pose;
  pose << position.x(), position.y(), position.z(), euler.x(), euler.y(),
      euler.z();
  return pose;
}

std::shared_ptr<mslam::VoxelHashMap>
makeMap(const mslam::SlamConfiguration &config) {
  auto map = std::make_shared<mslam::VoxelHashMap>(
      config.map_parameters.resolution,
      config.map_parameters.max_points_per_voxel);
  map->setNumAdjacentVoxelSearch(config.map_parameters.search_radius);
  return map;
}

/// The localization start of a map held in memory: what loadLocalizationMap()
/// builds from a PLY, minus the file.
mslam::LocalizationStart makeStart(const mslam::SlamConfiguration &config,
                                   const MapCloud &map,
                                   const std::shared_ptr<spdlog::logger> &log) {
  mslam::LocalizationMapParameters parameters;
  parameters.voxel_size = config.map_parameters.resolution;
  parameters.max_points_per_voxel = config.map_parameters.max_points_per_voxel;
  parameters.search_radius = config.map_parameters.search_radius;
  parameters.coarse = mslam::coarseMapParameters(
      mslam::InitialAlignerParameters::fromLocalization(config.localization),
      *log);
  std::vector<std::shared_ptr<const mslam::PointCloud>> clouds{map};
  return mslam::LocalizationStart{
      .map = mslam::LocalizationMap::forStartup(std::move(clouds), parameters),
      .map_path = "in-memory",
      .map_hash = "",
      .hints = mslam::startHints(config.localization),
  };
}

/// The synchronous replay: the recording in file order on this thread, each
/// scan held until the IMU stream has reached its end (as bench_slam does).
/// Switches are applied between scans, before the given 1-based scan.
Outcome replay(mslam::SlamConfiguration config, const ReplayOptions &options,
               const std::string &recording_name) {
  const auto logger = quietLogger();
  config.parameters.num_threads = options.threads;
  if (options.hint) {
    config.localization.initial_pose = *options.hint;
  }
  SuiteOutput output;
  Outcome run;

  std::optional<mslam::LocalizationStart> start;
  std::shared_ptr<mslam::IMap> registration_map;
  if (options.map) {
    config.mode = mslam::SlamMode::Localization;
    start = makeStart(config, options.map, logger);
    run.version_at_start = start->map.map().contentVersion();
    registration_map = start->map.registrationMap();
  } else {
    config.mode = mslam::SlamMode::Mapping;
    registration_map = makeMap(config);
  }
  mslam::Slam slam(logger, config, registration_map);
  mslam::SlamPipeline pipeline(slam, config, logger, output, std::move(start));
  if (options.map) {
    run.initial_chunks = output.increments_;
  }

  std::optional<std::uint64_t> frozen_version;
  const auto observeLocalization = [&] {
    if (pipeline.localizer() == nullptr) {
      run.states.push_back(-1);
      return;
    }
    const auto version = pipeline.localizer()->map().map().contentVersion();
    if (!frozen_version) {
      frozen_version = version;
    }
    run.version_constant = run.version_constant && version == frozen_version;
    const auto state = pipeline.localizer()->state();
    run.states.push_back(static_cast<int>(state));
    if (state == mslam::LocalizationState::Lost && !run.first_lost_scan) {
      run.first_lost_scan = run.scans;
    }
  };

  const auto applySwitches = [&](std::size_t next_switch_index) {
    while (next_switch_index < options.switches.size() &&
           options.switches[next_switch_index].scan == run.scans + 1) {
      const SwitchRequest &request = options.switches[next_switch_index++];
      SwitchRecord record;
      record.scan = request.scan;
      record.mode = request.mode;
      record.before = publishedPose(pipeline, slam);
      record.drained = record.before;
      mslam::PointCloud frozen;
      if (request.mode == mslam::SlamMode::Mapping &&
          pipeline.localizer() != nullptr) {
        // The points the frozen map holds, to look them up after the switch.
        frozen =
            pipeline.localizer()->map().map().getPointCloudRepresentation();
        record.frozen_points = frozen.size();
      }
      if (request.mode == mslam::SlamMode::Localization &&
          options.finish_before_localization) {
        pipeline.finish();
        record.drained = publishedPose(pipeline, slam);
      }
      record.change = pipeline.setMode(request.mode);
      record.after = publishedPose(pipeline, slam);
      if (request.mode == mslam::SlamMode::Mapping &&
          record.change.switched()) {
        const auto &map = *slam.map();
        for (const auto &point : frozen) {
          record.frozen_missing +=
              map.getClosestNeighbor(point).second > 0.0F ? 1U : 0U;
        }
        record.map_points_after = map.getPointCloudRepresentation().size();
      }
      run.switches.push_back(std::move(record));
    }
    return next_switch_index;
  };

  std::size_t next_switch = 0;
  std::deque<mslam::Scan> pending;
  bool stopped = false;
  const auto drain = [&](bool flush) {
    while (!stopped && !pending.empty() &&
           (flush || pipeline.imuCovers(pending.front()))) {
      next_switch = applySwitches(next_switch);
      pipeline.processSyncedScan(pending.front());
      pending.pop_front();
      ++run.scans;
      observeLocalization();
      stopped = options.max_scans != 0 && run.scans >= options.max_scans;
    }
  };

  msensor::ScanPlayer player{recordingPath(recording_name)};
  while (!stopped && player.next()) {
    const auto &entry = player.getLastEntry();
    if (entry.entry_case() == sensors::RecordingEntry::kImu) {
      pipeline.pushImu(msensor::fromProtobuf(entry.imu()));
      drain(false);
    } else if (entry.entry_case() == sensors::RecordingEntry::kScan) {
      auto scan = msensor::fromProtobuf(entry.scan());
      if (scan.points.empty()) {
        continue;
      }
      pending.push_back(std::move(scan));
      drain(false);
    }
  }
  drain(true);
  pipeline.finish(); // pose graph: seal the last keyframe (no-op otherwise)

  const auto result = pipeline.backendResult();
  run.rows = mslam::resolveTrajectory(pipeline.scanRecords(), result.get());
  run.final_pose = publishedPose(pipeline, slam);
  run.final_transform = pipeline.mapFromOdom() * slam.getTransform();
  run.transformed_scans = output.transformedScans();
  run.increments = output.increments_;
  run.resets = output.resets_;
  run.clears = output.clears_;
  run.keyframe_resets = output.keyframe_resets_;
  run.modes = output.modes_;
  run.published = concatenate(output);
  run.map_points = slam.map()->getPointCloudRepresentation().size();
  for (const auto &segment : pipeline.modeSegments()) {
    run.segment_modes.push_back(segment.mode);
    run.segment_starts.push_back(segment.start_ns);
  }
  if (const auto *localizer = pipeline.localizer()) {
    run.localized = true;
    run.state = localizer->state();
    run.counters = localizer->counters();
    run.accepted_scan = pipeline.localizationAcceptedScan();
    run.confirmed_scan = pipeline.localizationConfirmedScan();
    run.version_at_end = localizer->map().map().contentVersion();
  }
  return run;
}

/// The same recording through the live loop (SlamRunner fed by the playback
/// driver on its own thread), a localization start in @p map.
struct LiveRun {
  Outcome run;
  mslam::integration::LiveOutcome outcome;
  mslam::LocalizationStatus status; ///< the last one the pipeline published
  std::vector<std::uint64_t> request_ids; ///< what the hook asked, in order
};

LiveRun replayLive(mslam::SlamConfiguration config, int threads,
                   const MapCloud &map, const std::string &recording_name) {
  const auto logger = quietLogger();
  config.parameters.num_threads = threads;
  config.mode = mslam::SlamMode::Localization;
  SuiteOutput output;
  auto start = makeStart(config, map, logger);
  LiveRun live;
  live.run.version_at_start = start.map.map().contentVersion();
  mslam::Slam slam(logger, config, start.map.registrationMap());
  mslam::SlamPipeline pipeline(slam, config, logger, output, std::move(start));
  live.run.initial_chunks = output.increments_;
  live.outcome =
      runLiveLoop(pipeline, config, logger, recordingPath(recording_name),
                  [&output] { return output.transformedScans(); });
  const auto result = pipeline.backendResult();
  live.run.scans = pipeline.timings().scans;
  live.run.rows =
      mslam::resolveTrajectory(pipeline.scanRecords(), result.get());
  live.run.final_pose = publishedPose(pipeline, slam);
  live.run.transformed_scans = output.transformedScans();
  live.run.increments = output.increments_;
  live.run.localized = pipeline.localizer() != nullptr;
  if (live.run.localized) {
    live.run.state = pipeline.localizer()->state();
    live.run.counters = pipeline.localizer()->counters();
    live.run.version_at_end =
        pipeline.localizer()->map().map().contentVersion();
  }
  return live;
}

/// The live loop with control requests made from the loop's own seam, right
/// before the scan each one names (SlamRunnerOptions::before_scan): the live
/// counterpart of the synchronous replay's switches. @p map set: a
/// localization start in it, else a mapping start. @p ask is called with the
/// runner and the 1-based scan about to be processed, and returns the ids of
/// the requests it made.
LiveRun replayLiveWithRequests(mslam::SlamConfiguration config, int threads,
                               const MapCloud &map,
                               const std::string &recording_name,
                               const std::function<std::vector<std::uint64_t>(
                                   mslam::SlamRunner &, std::size_t)> &ask) {
  const auto logger = quietLogger();
  config.parameters.num_threads = threads;
  SuiteOutput output;
  std::optional<mslam::LocalizationStart> start;
  std::shared_ptr<mslam::IMap> registration_map;
  if (map) {
    config.mode = mslam::SlamMode::Localization;
    start = makeStart(config, map, logger);
    registration_map = start->map.registrationMap();
  } else {
    config.mode = mslam::SlamMode::Mapping;
    registration_map = makeMap(config);
  }
  mslam::Slam slam(logger, config, registration_map);
  mslam::SlamPipeline pipeline(slam, config, logger, output, std::move(start));
  LiveRun live;
  live.outcome = runLiveLoop(
      pipeline, config, logger, recordingPath(recording_name),
      [&output] { return output.transformedScans(); },
      [&](mslam::SlamRunner &runner, std::size_t next_scan) {
        for (const auto id : ask(runner, next_scan)) {
          live.request_ids.push_back(id);
        }
      });
  pipeline.finish(); // pose graph: seal the last keyframe, as the replay does
  const auto result = pipeline.backendResult();
  live.run.scans = pipeline.timings().scans;
  live.run.rows =
      mslam::resolveTrajectory(pipeline.scanRecords(), result.get());
  live.run.final_pose = publishedPose(pipeline, slam);
  live.run.transformed_scans = output.transformedScans();
  live.run.increments = output.increments_;
  live.run.modes = output.modes_;
  live.run.localized = pipeline.localizer() != nullptr;
  if (const auto *localizer = pipeline.localizer()) {
    live.run.state = localizer->state();
    live.run.counters = localizer->counters();
    live.run.accepted_scan = pipeline.localizationAcceptedScan();
    live.run.confirmed_scan = pipeline.localizationConfirmedScan();
  }
  for (const auto &segment : pipeline.modeSegments()) {
    live.run.segment_modes.push_back(segment.mode);
    live.run.segment_starts.push_back(segment.start_ns);
  }
  live.status = output.status_;
  return live;
}

// --- Comparisons -------------------------------------------------------------

struct Deviation {
  double median_m = 0.0;
  double p99_m = 0.0;
  double max_m = 0.0;
  std::size_t max_row = 0;
  double median_rad = 0.0;
  double p99_rad = 0.0;
  double max_rad = 0.0;
};

double percentile(std::vector<double> values, double fraction) {
  std::sort(values.begin(), values.end());
  return values[static_cast<std::size_t>(fraction * (values.size() - 1))];
}

/// Row by row, from @p first_row on. The stamps must match.
Deviation deviation(const std::vector<mslam::StampedPose> &a,
                    const std::vector<mslam::StampedPose> &b,
                    std::size_t first_row) {
  EXPECT_EQ(a.size(), b.size());
  std::vector<double> translation;
  std::vector<double> rotation;
  Deviation result;
  for (std::size_t i = first_row; i < std::min(a.size(), b.size()); ++i) {
    EXPECT_EQ(a[i].stamp_ns, b[i].stamp_ns) << "row " << i;
    const Eigen::Affine3d delta = a[i].pose.inverse() * b[i].pose;
    translation.push_back(delta.translation().norm());
    rotation.push_back(Eigen::AngleAxisd(delta.rotation()).angle());
    if (translation.back() >= result.max_m) {
      result.max_m = translation.back();
      result.max_row = i;
    }
    result.max_rad = std::max(result.max_rad, rotation.back());
  }
  result.median_m = percentile(translation, 0.5);
  result.p99_m = percentile(translation, 0.99);
  result.median_rad = percentile(rotation, 0.5);
  result.p99_rad = percentile(rotation, 0.99);
  return result;
}

/// Bit for bit: stamps and pose matrices of every row, the final pose, the
/// scan counts.
void expectIdentical(const Outcome &a, const Outcome &b,
                     const std::string &what) {
  EXPECT_EQ(a.scans, b.scans) << what;
  ASSERT_EQ(a.rows.size(), b.rows.size()) << what;
  std::size_t differing = 0;
  for (std::size_t i = 0; i < a.rows.size(); ++i) {
    differing += (a.rows[i].stamp_ns != b.rows[i].stamp_ns ||
                  a.rows[i].pose.matrix() != b.rows[i].pose.matrix())
                     ? 1U
                     : 0U;
  }
  EXPECT_EQ(differing, 0U) << what << ": rows that differ";
  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(a.final_pose[i], b.final_pose[i])
        << what << ": final pose[" << i << "]";
  }
}

double translationJump(const mslam::Pose3D &a, const mslam::Pose3D &b) {
  return (a.head<3>() - b.head<3>()).norm();
}

double rotationJump(const mslam::Pose3D &a, const mslam::Pose3D &b) {
  return (a.tail<3>() - b.tail<3>()).norm();
}

/// The largest step between consecutive rows in [first, last] and the median
/// step of the whole trajectory.
struct Steps {
  double median_m = 0.0;
  double max_m = 0.0;
};

Steps stepsAround(const std::vector<mslam::StampedPose> &rows,
                  std::size_t first, std::size_t last) {
  std::vector<double> all;
  Steps steps;
  for (std::size_t i = 1; i < rows.size(); ++i) {
    const double step =
        (rows[i].pose.translation() - rows[i - 1].pose.translation()).norm();
    all.push_back(step);
    if (i >= first && i <= last) {
      steps.max_m = std::max(steps.max_m, step);
    }
  }
  steps.median_m = percentile(all, 0.5);
  return steps;
}

std::ostream &operator<<(std::ostream &os, const Deviation &d) {
  return os << "translation median " << 1e3 * d.median_m << " p99 "
            << 1e3 * d.p99_m << " max " << 1e3 * d.max_m << " mm (row "
            << d.max_row << "), rotation median " << 1e3 * d.median_rad
            << " p99 " << 1e3 * d.p99_rad << " max " << 1e3 * d.max_rad
            << " mrad";
}

// === SlamLocalization ========================================================

// The map is the pose graph's published map of the recording, replayed
// synchronously; the recording is then localized in it from the identity (the
// hint of the config is the origin).
class SlamLocalization : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    if (!hasRecordings({"living_room_garden"})) {
      return;
    }
    const auto config = loadConfig("mslam_pose_graph.jsonc");
    mapping_ = replay(config, {.threads = 4}, "living_room_garden");
    map_ = mapping_->published;

    localized_1_ =
        replay(config, {.threads = 1, .map = map_}, "living_room_garden");
    if (mslam::ParallelExecutor::available()) {
      localized_4_ =
          replay(config, {.threads = 4, .map = map_}, "living_room_garden");
    }
    live_ = replayLive(config, 1, map_, "living_room_garden");
    // Inside the basin: 0.3 m and 10 degrees off the true start, with the
    // default window (position sigma 0.5 m, heading sigma 15 degrees).
    inside_ = replay(config,
                     {.threads = 4,
                      .map = map_,
                      .hint = mslam::InitialPose{0.3, 0.0, 0.0, 0.1745}},
                     "living_room_garden");
    // Far outside: 2 m and 90 degrees.
    outside_ = replay(config,
                      {.threads = 4,
                       .map = map_,
                       .hint = mslam::InitialPose{2.0, 0.0, 0.0, 1.5708}},
                      "living_room_garden");

    // The live loop starts with the far hint, waits for a pose, and is given
    // the true one by a SetPose request right before scan 31 (the first scan
    // after the three rejected windows). Scans 31 to 40 are the new window.
    {
      auto far = config;
      far.localization.initial_pose = mslam::InitialPose{2.0, 0.0, 0.0, 1.5708};
      recovered_ = replayLiveWithRequests(
          far, 1, map_, "living_room_garden",
          [](mslam::SlamRunner &runner, std::size_t next_scan) {
            std::vector<std::uint64_t> ids;
            if (next_scan == 31) {
              mslam::AlignmentHint hint;
              hint.position_sigma = 0.1;
              hint.heading_sigma = 0.1;
              ids.push_back(runner.requestSetPose(hint, true));
            }
            return ids;
          });
    }

    std::cout << "Map: " << map_->size() << " published points, mapping run "
              << mapping_->scans << " scans\n"
              << "Localized (1 thread) vs mapping rows: "
              << deviation(localized_1_->rows, mapping_->rows, 10) << "\n"
              << "Hint 0.3 m / 10 deg vs unperturbed: "
              << deviation(inside_->rows, localized_1_->rows, 0) << "\n"
              << "Hint 2 m / 90 deg: " << toString(outside_->state)
              << ", windows " << outside_->counters.windows_aligned << "\n";
  }

  static void TearDownTestSuite() {
    mapping_.reset();
    localized_1_.reset();
    localized_4_.reset();
    live_.reset();
    inside_.reset();
    outside_.reset();
    recovered_.reset();
    map_.reset();
  }

  void SetUp() override {
    if (!mapping_.has_value()) {
      GTEST_SKIP() << "Missing recording test/data/living_room_garden.pbscan "
                      "(untracked sample data)";
    }
  }

  static MapCloud map_;
  static std::optional<Outcome> mapping_;
  static std::optional<Outcome> localized_1_;
  static std::optional<Outcome> localized_4_;
  static std::optional<LiveRun> live_;
  static std::optional<Outcome> inside_;
  static std::optional<Outcome> outside_;
  static std::optional<LiveRun> recovered_;
};

MapCloud SlamLocalization::map_;
std::optional<Outcome> SlamLocalization::mapping_;
std::optional<Outcome> SlamLocalization::localized_1_;
std::optional<Outcome> SlamLocalization::localized_4_;
std::optional<LiveRun> SlamLocalization::live_;
std::optional<Outcome> SlamLocalization::inside_;
std::optional<Outcome> SlamLocalization::outside_;
std::optional<LiveRun> SlamLocalization::recovered_;

// The recording in its own map: initialized from the identity at the first
// window, tracked to the end, never Lost.
TEST_F(SlamLocalization, ItsOwnMapIsTrackedToTheEndWithoutALostScan) {
  for (const Outcome *run : {&*localized_1_, &live_->run}) {
    ASSERT_TRUE(run->localized);
    EXPECT_EQ(run->state, mslam::LocalizationState::Tracking);
    EXPECT_EQ(run->counters.lost_scans, 0U);
    EXPECT_EQ(run->counters.lost_runs, 0U);
    EXPECT_EQ(run->counters.discarded_acceptances, 0U);
  }
  const Outcome &run = *localized_1_;
  EXPECT_EQ(run.counters.windows_aligned, 1U);
  EXPECT_EQ(run.counters.gave_up, 0U);
  ASSERT_TRUE(run.accepted_scan.has_value());
  ASSERT_TRUE(run.confirmed_scan.has_value());
  // The window is the first init_scans scans, the confirmation the next one.
  EXPECT_EQ(*run.accepted_scan, 10U);
  EXPECT_EQ(*run.confirmed_scan, 11U);
  EXPECT_EQ(run.counters.tracked_scans, run.scans - 10);
  EXPECT_EQ(run.rows.size(), run.scans); // a row per scan, the window's too
  EXPECT_FALSE(run.first_lost_scan.has_value());
}

// Measured 2026-12-13 (dev container, aarch64, GCC 16) against the pose-graph
// mapping rows, from row 10 on: translation median 4.1 mm, p99 28.6 mm, max
// 61.6 mm (row 729, almost all of it in z); rotation median 1.17 mrad, p99 8.29
// mrad, max 11.76 mrad (row 742). The seams of the mapping trajectory (max 9.9
// mm) are the wrong yardstick: rows 700 to 750 are a stretch where the two
// mapping runs (odometry and pose graph) differ from each other by up to 28.6
// mm and 17.2 mrad, the fit is the noisiest of the recording (21 mm RMS, 8 to
// 14 mm elsewhere), and a localization in the odometry's own map deviates from
// the odometry rows by up to 34 mm in the same stretch. Both trajectories fit
// the frozen map equally (docs/localization_history.md, Step 4e,
// "Self-localization deviation"). The bounds are about 1.3 times the measured
// maxima: they catch a frame, a stamp or a map mix-up (centimetres to metres),
// not millimetres of accuracy.
TEST_F(SlamLocalization, TheTrajectoryStaysNearTheMappingRun) {
  const Outcome &run = *localized_1_;
  const Deviation d = deviation(run.rows, mapping_->rows, 10);
  RecordProperty("max_deviation_mm", std::to_string(1e3 * d.max_m));
  EXPECT_LT(d.median_m, 0.008) << d;
  EXPECT_LT(d.p99_m, 0.040) << d;
  EXPECT_LT(d.max_m, 0.080) << d;
  EXPECT_LT(d.median_rad, 0.003) << d;
  EXPECT_LT(d.p99_rad, 0.012) << d;
  EXPECT_LT(d.max_rad, 0.016) << d;
  // The first window sits at the accepted pose, 0.8 mm from the identity the
  // mapping run seeds its first scans at.
  for (std::size_t i = 0; i < 10; ++i) {
    EXPECT_LT(
        (run.rows[i].pose.translation() - mapping_->rows[i].pose.translation())
            .norm(),
        0.002)
        << "window row " << i;
  }
  EXPECT_LT(translationJump(run.final_pose, mapping_->final_pose), 0.01);
}

// The frozen map is never written: its content version is the one it had when
// it was loaded, and after the chunks of the start nothing else is published.
TEST_F(SlamLocalization, TheMapIsNeverWrittenAndNothingIsRepublished) {
  const Outcome &run = *localized_1_;
  ASSERT_TRUE(run.version_at_start.has_value());
  EXPECT_EQ(run.version_at_end, run.version_at_start);
  EXPECT_TRUE(run.version_constant);
  // Only the start's chunks (the map, at most 65536 points each), once.
  EXPECT_GT(run.initial_chunks, 0U);
  EXPECT_EQ(run.increments, run.initial_chunks);
  EXPECT_EQ(run.resets, 0U);
  EXPECT_EQ(run.clears, 0U);
  EXPECT_EQ(run.modes.size(), 1U);
  // The version counter is process-wide: each run compares with its own start.
  for (const Outcome *other : {&live_->run, &*inside_, &*outside_}) {
    EXPECT_EQ(other->increments, run.initial_chunks);
    ASSERT_TRUE(other->version_at_start.has_value());
    EXPECT_EQ(other->version_at_end, other->version_at_start);
  }
}

// One transformed scan per scan in every mode and outcome, also while
// initializing or waiting for a pose.
TEST_F(SlamLocalization, EveryScanPublishesExactlyOneTransformedScan) {
  const std::size_t scans = mapping_->scans;
  EXPECT_EQ(scans, 1129U);
  EXPECT_EQ(mapping_->transformed_scans, scans);
  for (const Outcome *run :
       {&*localized_1_, &live_->run, &*inside_, &*outside_}) {
    EXPECT_EQ(run->scans, scans);
    EXPECT_EQ(run->transformed_scans, scans);
  }
  if (localized_4_) {
    EXPECT_EQ(localized_4_->transformed_scans, scans);
  }
  EXPECT_EQ(live_->outcome.emitted_scans, scans);
}

// The thread count cannot change the result: the parallel search and normals
// write each result into their own slot.
TEST_F(SlamLocalization, FourThreadsMatchOneThreadBitForBit) {
  if (!localized_4_) {
    GTEST_SKIP() << "built without TBB";
  }
  expectIdentical(*localized_1_, *localized_4_, "4 threads against 1");
  EXPECT_EQ(localized_4_->counters.lost_scans, 0U);
}

// The live loop over a lossless source is the same computation as the
// synchronous replay: the same windows, the same alignment, the same rows.
TEST_F(SlamLocalization, TheLiveLoopMatchesTheSynchronousReplay) {
  ASSERT_TRUE(live_->outcome.finished)
      << "The live run did not consume the recording";
  EXPECT_EQ(live_->outcome.dropped_scans, 0U);
  EXPECT_EQ(live_->outcome.imu_wait_timeouts, 0U);
  EXPECT_EQ(live_->run.scans, live_->outcome.emitted_scans);
  EXPECT_EQ(live_->run.counters.tracked_scans,
            localized_1_->counters.tracked_scans);
  expectIdentical(live_->run, *localized_1_, "live loop against synchronous");
}

// A hint inside the basin (0.3 m, 10 degrees, the default window) is accepted
// at the first window and the trajectory is the unperturbed one: the aligner
// refines to the same pose, so the difference is rounding. Measured 2026-12-13:
// at most 3e-5 mm and 4e-6 mrad at any row; the bounds (0.01 mm, 0.01 mrad)
// leave a wide margin and still catch any real difference.
TEST_F(SlamLocalization, AHintInsideTheBasinConvergesToTheSameTrajectory) {
  const Outcome &run = *inside_;
  ASSERT_TRUE(run.localized);
  EXPECT_EQ(run.state, mslam::LocalizationState::Tracking);
  EXPECT_EQ(run.counters.lost_scans, 0U);
  EXPECT_EQ(run.counters.windows_aligned, 1U);
  ASSERT_TRUE(run.accepted_scan.has_value());
  EXPECT_EQ(*run.accepted_scan, 10U);
  const Deviation d = deviation(run.rows, localized_1_->rows, 0);
  EXPECT_LT(d.max_m, 1e-5) << d;
  EXPECT_LT(d.max_rad, 1e-5) << d;
}

// A hint far outside (2 m and 90 degrees) finds nothing the gates accept: the
// three windows are rejected, the pipeline waits for a pose and no row is
// written; the scans still publish their transformed scan.
TEST_F(SlamLocalization, AHintFarOutsideEndsWaitingForAPose) {
  const Outcome &run = *outside_;
  ASSERT_TRUE(run.localized);
  EXPECT_EQ(run.state, mslam::LocalizationState::WaitingForPose);
  EXPECT_EQ(run.counters.accepted, 0U);
  EXPECT_EQ(run.counters.gave_up, 1U);
  EXPECT_EQ(run.counters.tracked_scans, 0U);
  EXPECT_FALSE(run.accepted_scan.has_value());
  EXPECT_TRUE(run.rows.empty());
  EXPECT_EQ(run.version_at_end, run.version_at_start);
}

// The way out of WaitingForPose: the live loop, started with a hint 2 m and 90
// degrees off, gives up after three windows (scan 30); a SetPose request with
// the true pose (the identity, small sigmas) made right before scan 31 starts a
// new window, which is accepted at scan 40 and tracked to the end, and the
// status names the request: it answered the hint, the alignment was accepted.
TEST_F(SlamLocalization, ASetPoseRequestRecoversARunWaitingForAPose) {
  const LiveRun &live = *recovered_;
  ASSERT_TRUE(live.outcome.finished);
  EXPECT_EQ(live.outcome.dropped_scans, 0U);
  ASSERT_EQ(live.request_ids.size(), 1U);
  const auto id = live.request_ids[0];

  // It had given up before the request, and recovered after it.
  EXPECT_EQ(live.run.counters.gave_up, 1U);
  EXPECT_EQ(live.run.counters.accepted, 1U);
  EXPECT_EQ(live.run.state, mslam::LocalizationState::Tracking);
  EXPECT_EQ(live.run.counters.lost_scans, 0U);
  ASSERT_TRUE(live.run.accepted_scan.has_value());
  EXPECT_EQ(*live.run.accepted_scan, 40U);

  // The status: the request applied, its hint the episode, the verdict.
  EXPECT_EQ(live.status.last_request.id, id);
  EXPECT_EQ(live.status.last_request.kind, mslam::RequestKind::SetPose);
  EXPECT_EQ(live.status.last_request.result, mslam::RequestResult::Applied);
  EXPECT_EQ(live.status.episode_request_id, id);
  EXPECT_EQ(live.status.state, mslam::LocalizationState::Tracking);
  EXPECT_TRUE(live.status.has_alignment);
  EXPECT_EQ(live.status.alignment_reason, mslam::AlignmentReason::Accepted);
  EXPECT_GE(live.status.alignment_matched_fraction, 0.95);
  EXPECT_LE(live.status.alignment_rms_m, 0.02);
  EXPECT_TRUE(live.status.has_tracking_fit);
  EXPECT_GT(live.status.map_points, 0U);

  // And the trajectory is the unperturbed one, to the accuracy of a start that
  // came 30 scans later: the sensor was still across scans 31 to 40, as across
  // 1 to 10, but a different window gives a slightly different gravity and bias
  // start. Measured 2026-12-13: median 0.22 mm / 0.06 mrad, p99 8.4 mm /
  // 1.6 mrad, max 14.8 mm / 2.7 mrad (row 723); the bounds leave about 2 times.
  const Outcome &reference = *localized_1_;
  ASSERT_EQ(live.run.rows.size(), reference.rows.size() - 30);
  const std::vector<mslam::StampedPose> tail(reference.rows.begin() + 30,
                                             reference.rows.end());
  const Deviation d = deviation(live.run.rows, tail, 0);
  EXPECT_LT(d.max_m, 0.03) << d;
  EXPECT_LT(d.max_rad, 0.006) << d;
}

// === SlamLocalizationSwitch ==================================================

// The runtime switch on the same recording, for the odometry and the pose-graph
// strategy: mapping until scan 800, localization in the map built so far until
// scan 1000, mapping again. The walk leaves the area covered by the first 400
// scans (up to 6 m away), so a map frozen at 400 loses the sensor; 800 is back
// inside what the map holds.
class SlamLocalizationSwitch : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    if (!hasRecordings({"living_room_garden"})) {
      return;
    }
    const std::vector<SwitchRequest> switches{
        {800, mslam::SlamMode::Localization}, {1000, mslam::SlamMode::Mapping}};
    const auto odometry = loadConfig("mslam.jsonc");
    const auto graph = loadConfig("mslam_pose_graph.jsonc");
    odometry_plain_ = replay(odometry, {.threads = 4}, "living_room_garden");
    graph_plain_ = replay(graph, {.threads = 4}, "living_room_garden");
    for (const int threads : {1, 4}) {
      if (threads == 4 && !mslam::ParallelExecutor::available()) {
        continue;
      }
      odometry_[threads == 1 ? 0 : 1] =
          replay(odometry, {.threads = threads, .switches = switches},
                 "living_room_garden");
      graph_[threads == 1 ? 0 : 1] =
          replay(graph, {.threads = threads, .switches = switches},
                 "living_room_garden");
    }
    // The live loop asks for the same switches from its own seam, so that
    // each one is applied right before the same scan.
    const auto ask = [&switches](mslam::SlamRunner &runner,
                                 std::size_t next_scan) {
      std::vector<std::uint64_t> ids;
      for (const SwitchRequest &request : switches) {
        if (request.scan == next_scan) {
          ids.push_back(runner.requestSetMode(request.mode));
        }
      }
      return ids;
    };
    odometry_live_ =
        replayLiveWithRequests(odometry, 1, nullptr, "living_room_garden", ask);
    graph_live_ =
        replayLiveWithRequests(graph, 1, nullptr, "living_room_garden", ask);
    // The drain of the back end alone: the same run with finish() right
    // before the switch, as far as that switch.
    drain_ = replay(graph,
                    {.threads = 4,
                     .switches = switches,
                     .finish_before_localization = true,
                     .max_scans = 810},
                    "living_room_garden");
    const auto &g = graph_[0]->switches;
    std::cout << "Switch, odometry: " << odometry_[0]->switches.size()
              << " switches; pose graph: first switch jump "
              << 1e3 * translationJump(g[0].before, g[0].after) << " mm / "
              << 1e3 * rotationJump(g[0].before, g[0].after)
              << " mrad, frozen map " << g[0].change.map_points << " points in "
              << g[0].change.map_voxels << " voxels built in "
              << g[0].change.build_ms << " ms\n";
  }

  static void TearDownTestSuite() {
    odometry_plain_.reset();
    graph_plain_.reset();
    odometry_[0].reset();
    odometry_[1].reset();
    graph_[0].reset();
    graph_[1].reset();
    odometry_live_.reset();
    graph_live_.reset();
    drain_.reset();
  }

  void SetUp() override {
    if (!odometry_plain_.has_value()) {
      GTEST_SKIP() << "Missing recording test/data/living_room_garden.pbscan "
                      "(untracked sample data)";
    }
  }

  static std::vector<const Outcome *> runs() {
    std::vector<const Outcome *> all;
    for (const auto *run :
         {&odometry_[0], &odometry_[1], &graph_[0], &graph_[1]}) {
      if (run->has_value()) {
        all.push_back(&**run);
      }
    }
    return all;
  }

  static std::optional<Outcome> odometry_plain_;
  static std::optional<Outcome> graph_plain_;
  /// With the switches, at 1 and 4 threads (the second absent without TBB).
  static std::optional<Outcome> odometry_[2];
  static std::optional<Outcome> graph_[2];
  static std::optional<Outcome> drain_;
  /// The live loop with requestSetMode from its seam, at 1 thread.
  static std::optional<LiveRun> odometry_live_;
  static std::optional<LiveRun> graph_live_;
};

std::optional<Outcome> SlamLocalizationSwitch::odometry_plain_;
std::optional<Outcome> SlamLocalizationSwitch::graph_plain_;
std::optional<Outcome> SlamLocalizationSwitch::odometry_[2];
std::optional<Outcome> SlamLocalizationSwitch::graph_[2];
std::optional<Outcome> SlamLocalizationSwitch::drain_;
std::optional<LiveRun> SlamLocalizationSwitch::odometry_live_;
std::optional<LiveRun> SlamLocalizationSwitch::graph_live_;

TEST_F(SlamLocalizationSwitch, BothSwitchesHappenAndTheSegmentsAreRecorded) {
  for (const Outcome *run : runs()) {
    ASSERT_EQ(run->switches.size(), 2U);
    EXPECT_TRUE(run->switches[0].change.switched())
        << run->switches[0].change.reason;
    EXPECT_TRUE(run->switches[1].change.switched())
        << run->switches[1].change.reason;
    EXPECT_GT(run->switches[0].change.map_points, 0U);
    ASSERT_EQ(run->segment_modes.size(), 3U);
    EXPECT_EQ(run->segment_modes[0], mslam::SlamMode::Mapping);
    EXPECT_EQ(run->segment_modes[1], mslam::SlamMode::Localization);
    EXPECT_EQ(run->segment_modes[2], mslam::SlamMode::Mapping);
    ASSERT_TRUE(run->segment_starts[1] && run->segment_starts[2]);
    EXPECT_LT(*run->segment_starts[0], *run->segment_starts[1]);
    EXPECT_LT(*run->segment_starts[1], *run->segment_starts[2]);
    // The map epoch never changes and the output hears each switch.
    EXPECT_EQ(run->resets, 0U);
    ASSERT_EQ(run->modes.size(), 3U);
    EXPECT_EQ(run->modes[1], mslam::SlamMode::Localization);
    EXPECT_EQ(run->modes[2], mslam::SlamMode::Mapping);
    // One transformed scan and one row per scan, switches or not.
    EXPECT_EQ(run->transformed_scans, run->scans);
    EXPECT_EQ(run->rows.size(), run->scans);
    // Localization in the middle, mapping at both ends.
    EXPECT_EQ(run->states[798], -1);
    EXPECT_EQ(run->states[799],
              static_cast<int>(mslam::LocalizationState::Tracking));
    EXPECT_EQ(run->states[998],
              static_cast<int>(mslam::LocalizationState::Tracking));
    EXPECT_EQ(run->states[999], -1);
    EXPECT_EQ(run->states.back(), -1);
  }
}

// No pose jump across the switch to mapping: the unfrozen map is the one the
// estimator was registering against, in the same frame.
TEST_F(SlamLocalizationSwitch, SwitchingToMappingIsNotAPoseJump) {
  for (const Outcome *run : runs()) {
    const SwitchRecord &s = run->switches[1];
    EXPECT_LT(translationJump(s.before, s.after), 1e-9);
    EXPECT_LT(rotationJump(s.before, s.after), 1e-9);
  }
}

// Odometry: the map frame is the odom frame, so the switch to localization
// moves nothing.
TEST_F(SlamLocalizationSwitch,
       SwitchingToLocalizationWithOdometryIsNotAPoseJump) {
  for (const Outcome *run : {&*odometry_[0], &*odometry_[1]}) {
    const SwitchRecord &s = run->switches[0];
    EXPECT_LT(translationJump(s.before, s.after), 1e-9);
    EXPECT_LT(rotationJump(s.before, s.after), 1e-9);
  }
}

// Pose graph: the switch drains the back end first, and that final optimization
// can move the map frame by a few millimetres (2.7 mm and 3.1 mrad here). The
// published jump is exactly that correction, nothing else: the same run with
// finish() called by the test right before the switch shows it, and the switch
// itself then adds nothing.
TEST_F(SlamLocalizationSwitch,
       SwitchingToLocalizationWithThePoseGraphPublishesTheDrain) {
  const SwitchRecord &drain = drain_->switches[0];
  ASSERT_TRUE(drain.change.switched()) << drain.change.reason;
  // finish() then the switch: the switch adds nothing to the drained pose.
  EXPECT_LT(translationJump(drain.drained, drain.after), 1e-9);
  EXPECT_LT(rotationJump(drain.drained, drain.after), 1e-9);
  for (const Outcome *run : {&*graph_[0], &*graph_[1]}) {
    const SwitchRecord &s = run->switches[0];
    // The jump of the switch alone is the correction of the drain.
    EXPECT_LT(translationJump(s.after, drain.after), 1e-9);
    EXPECT_LT(rotationJump(s.after, drain.after), 1e-9);
    EXPECT_LT(translationJump(s.before, drain.before), 1e-9);
    RecordProperty("drain_jump_mm",
                   std::to_string(1e3 * translationJump(s.before, s.after)));
    // A drain is a loop correction: millimetres, not a lost map.
    EXPECT_LT(translationJump(s.before, s.after), 0.02);
    EXPECT_LT(rotationJump(s.before, s.after), 0.02);
  }
}

// The frozen map is the published one and never written while localizing.
TEST_F(SlamLocalizationSwitch, TheFrozenMapIsNotWrittenWhileLocalizing) {
  for (const Outcome *run : runs()) {
    // Its content version never changes between the two switches ...
    EXPECT_TRUE(run->version_constant);
    // ... and it holds as many points when the switch back comes as it was
    // built with.
    EXPECT_GT(run->switches[0].change.map_points, 0U);
    EXPECT_EQ(run->switches[1].frozen_points,
              run->switches[0].change.map_points);
  }
}

// After the switch back the registration map holds every point that was
// frozen, and new scans extend it.
TEST_F(SlamLocalizationSwitch, TheMapAfterTheSwitchBackContainsTheFrozenOne) {
  for (const Outcome *run : runs()) {
    const SwitchRecord &s = run->switches[1];
    EXPECT_GT(s.frozen_points, 0U);
    EXPECT_EQ(s.frozen_missing, 0U);
    EXPECT_GE(s.map_points_after, s.frozen_points);
    // The last 129 scans were mapped into it (and pruned around the sensor by
    // map.max_range): the map is not the frozen one any more.
    EXPECT_NE(run->map_points, s.frozen_points);
  }
}

// The trajectory goes on across both switches: no step larger than twice the
// median step, and the end is where the unswitched run ends.
TEST_F(SlamLocalizationSwitch,
       TheTrajectoryHasNoStepAtTheSwitchesAndEndsWhereTheMappingRunDoes) {
  for (const Outcome *run : runs()) {
    const Steps steps = stepsAround(run->rows, 795, 805);
    const Steps later = stepsAround(run->rows, 995, 1005);
    EXPECT_LT(steps.max_m, 2.0 * steps.median_m);
    EXPECT_LT(later.max_m, 2.0 * later.median_m);
  }
  EXPECT_LT(
      translationJump(odometry_[0]->final_pose, odometry_plain_->final_pose),
      0.005);
  EXPECT_LT(translationJump(graph_[0]->final_pose, graph_plain_->final_pose),
            0.01);
  // Mapping until 800 is the run it would have been: the rows before the first
  // switch are the unswitched run's (odometry: exactly the same).
  for (std::size_t i = 0; i < 799; ++i) {
    ASSERT_EQ(odometry_[0]->rows[i].pose.matrix(),
              odometry_plain_->rows[i].pose.matrix())
        << "row " << i;
  }
}

TEST_F(SlamLocalizationSwitch, FourThreadsMatchOneThreadBitForBit) {
  if (!odometry_[1]) {
    GTEST_SKIP() << "built without TBB";
  }
  expectIdentical(*odometry_[0], *odometry_[1],
                  "odometry, 4 threads against 1");
  expectIdentical(*graph_[0], *graph_[1], "pose graph, 4 threads against 1");
  for (std::size_t i = 0; i < 2; ++i) {
    EXPECT_EQ(graph_[0]->switches[i].after, graph_[1]->switches[i].after);
    EXPECT_EQ(graph_[0]->switches[i].change.map_points,
              graph_[1]->switches[i].change.map_points);
  }
}

// The live loop with SetMode requests (SlamRunner::requestSetMode, made from
// its before_scan seam) is the synchronous `--switch` replay: the requests are
// applied right before scans 800 and 1000 on the loop thread, and every row and
// the final pose are the same bits. Odometry and pose graph.
TEST_F(SlamLocalizationSwitch, TheLiveLoopSwitchesLikeTheSynchronousReplay) {
  const struct {
    const char *what;
    const LiveRun *live;
    const Outcome *sync;
  } pairs[] = {{"odometry", &*odometry_live_, &*odometry_[0]},
               {"pose graph", &*graph_live_, &*graph_[0]}};
  for (const auto &pair : pairs) {
    SCOPED_TRACE(pair.what);
    const LiveRun &live = *pair.live;
    ASSERT_TRUE(live.outcome.finished)
        << "The live run did not consume the recording";
    EXPECT_EQ(live.outcome.dropped_scans, 0U);
    EXPECT_EQ(live.outcome.imu_wait_timeouts, 0U);
    EXPECT_EQ(live.run.scans, live.outcome.emitted_scans);
    ASSERT_EQ(live.request_ids.size(), 2U);
    EXPECT_LT(live.request_ids[0], live.request_ids[1]);

    // Both switches ended as applied, told through the status by their ids.
    ASSERT_EQ(live.status.recent_requests.size(), 2U);
    for (std::size_t i = 0; i < 2; ++i) {
      EXPECT_EQ(live.status.recent_requests[i].id, live.request_ids[i]);
      EXPECT_EQ(live.status.recent_requests[i].kind,
                mslam::RequestKind::SetMode);
      EXPECT_EQ(live.status.recent_requests[i].result,
                mslam::RequestResult::Applied)
          << live.status.recent_requests[i].reason;
    }
    EXPECT_EQ(live.status.last_request.id, live.request_ids[1]);
    EXPECT_EQ(live.status.mode, mslam::SlamMode::Mapping);

    // The same segments, starting at the same scans, and the same bits.
    EXPECT_EQ(live.run.segment_modes, pair.sync->segment_modes);
    EXPECT_EQ(live.run.segment_starts, pair.sync->segment_starts);
    EXPECT_EQ(live.run.modes, pair.sync->modes);
    expectIdentical(live.run, *pair.sync, "live loop against synchronous");
  }
}

// === SlamLocalizationCrossSession ============================================

// The map of one session (`full-house`, the pose graph's published map) and the
// other recordings of the same house.
//
// living-room-v2 is localized to the end. full-house-fast leaves the mapped
// area: the walk goes through rooms the `full-house` map does not hold between
// about scans 935 and 1130. Measured 2026-12-13 (bench_coverage, the fast
// recording's own mapping trajectory moved into the map's frame): the fraction
// of a scan within the 0.3 m gate of the map falls from 1.0 to 0.7 at scan 960,
// 0.3 at 1020 and 0.1 at 1060, and is back at 0.95 and more from scan 1140; the
// localization's matched fraction falls the same way (below 0.5 from scan 996),
// so the tracking does not fail inside the map: the area is not in it. The
// Localizer is Lost after 5 bad scans (scan about 1000), the pose diverges
// while it is Lost (3 m at scan 1080), and 10 s later (scan about 1209) it
// waits for a pose: a Lost pose never finds its way back, the sensor is long
// back in the map by then. Recovery is a pose from outside (Step 5) or a new
// alignment, which is not in this version; the test pins the outcome so a
// change of the Lost policy shows up.
class SlamLocalizationCrossSession : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    if (!hasRecordings({"full-house", "living-room-v2", "full-house-fast"})) {
      return;
    }
    const auto config = loadConfig("mslam_pose_graph.jsonc");
    const auto mapping = replay(config, {.threads = 4}, "full-house");
    map_ = mapping.published;
    v2_ = replay(config, {.threads = 4, .map = map_}, "living-room-v2");
    fast_ = replay(config, {.threads = 4, .map = map_}, "full-house-fast");
    std::cout << "Map: " << map_->size() << " published points; living-room-v2 "
              << "accepted at scan " << v2_->accepted_scan.value_or(0)
              << ", tracked " << v2_->counters.tracked_scans << ", lost "
              << v2_->counters.lost_scans << "; full-house-fast accepted at "
              << fast_->accepted_scan.value_or(0) << ", first Lost scan "
              << fast_->first_lost_scan.value_or(0) << ", Lost scans "
              << fast_->counters.lost_scans << ", rows " << fast_->rows.size()
              << ", ends " << toString(fast_->state) << "\n";
  }

  static void TearDownTestSuite() {
    v2_.reset();
    fast_.reset();
    map_.reset();
  }

  void SetUp() override {
    if (!v2_.has_value()) {
      GTEST_SKIP() << "Missing recordings test/data/{full-house,living-room-v2,"
                      "full-house-fast}.pbscan (untracked sample data)";
    }
  }

  static MapCloud map_;
  static std::optional<Outcome> v2_;
  static std::optional<Outcome> fast_;
};

MapCloud SlamLocalizationCrossSession::map_;
std::optional<Outcome> SlamLocalizationCrossSession::v2_;
std::optional<Outcome> SlamLocalizationCrossSession::fast_;

// A recording of the same house from another session: accepted at the first
// window of the default hint (the map's origin is the session's start) and
// tracked to the end.
TEST_F(SlamLocalizationCrossSession, AnotherSessionIsTrackedToTheEnd) {
  const Outcome &run = *v2_;
  ASSERT_TRUE(run.localized);
  EXPECT_EQ(run.state, mslam::LocalizationState::Tracking);
  EXPECT_EQ(run.counters.lost_scans, 0U);
  EXPECT_EQ(run.counters.windows_aligned, 1U);
  ASSERT_TRUE(run.accepted_scan.has_value());
  EXPECT_EQ(*run.accepted_scan, 10U);
  EXPECT_EQ(run.counters.tracked_scans, run.scans - 10);
  EXPECT_EQ(run.transformed_scans, run.scans);
  EXPECT_TRUE(run.version_constant);
  EXPECT_EQ(run.version_at_end, run.version_at_start);
}

TEST_F(SlamLocalizationCrossSession, TheFastWalkLeavesTheMapAndNeverComesBack) {
  const Outcome &run = *fast_;
  ASSERT_TRUE(run.localized);
  ASSERT_TRUE(run.accepted_scan.has_value());
  EXPECT_EQ(*run.accepted_scan, 10U);
  // Tracked well into the recording, then Lost where the map ends.
  ASSERT_TRUE(run.first_lost_scan.has_value());
  EXPECT_GT(*run.first_lost_scan, 900U);
  EXPECT_LT(*run.first_lost_scan, 1100U);
  EXPECT_EQ(run.counters.lost_runs, 1U);
  EXPECT_EQ(run.state, mslam::LocalizationState::WaitingForPose);
  // After the first Lost scan the state is never Tracking again.
  for (std::size_t i = *run.first_lost_scan; i < run.states.size(); ++i) {
    EXPECT_NE(run.states[i],
              static_cast<int>(mslam::LocalizationState::Tracking))
        << "scan " << i + 1;
  }
  // The map is untouched by all of it, and one transformed scan per scan.
  EXPECT_TRUE(run.version_constant);
  EXPECT_EQ(run.version_at_end, run.version_at_start);
  EXPECT_EQ(run.transformed_scans, run.scans);
}

} // namespace
