// A saved run of a real recording (living_room_garden, pose graph): the same
// folder from two replays, the same files as the loose ones, the same results
// from reading it back, and the runs of the live program.

#include "ReplayHarness.hh"
#include "msensor/bus/topic.hh"
#include "msensor/conversions/camera_conversions.hh"
#include "msensor/recorder/scan_player.hh"
#include "mslam/slam/LocalizationMapLoader.hh"
#include "mslam/slam/MapProvenance.hh"
#include "mslam/slam/PlyIO.hh"
#include "mslam/slam/Slam.hh"
#include "mslam/slam/dense/DenseCloudExport.hh"
#include "mslam/slam/live/LiveRuns.hh"
#include "mslam/slam/run/RunFolder.hh"
#include "mslam/slam/run/RunWriter.hh"
#include "mslam/utils/FileHash.hh"

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

namespace fs = std::filesystem;

const fs::path k_source_dir = MSLAM_SOURCE_DIR;
const fs::path k_recording =
    k_source_dir / "test/data/living_room_garden.pbscan";
const fs::path k_config =
    k_source_dir / "test/integration/mslam_pose_graph.jsonc";
// Scans of a localization run: enough to initialize and track.
constexpr std::size_t k_localized_scans = 60;

std::string readFile(const fs::path &path) {
  std::ifstream file(path, std::ios::binary);
  std::ostringstream text;
  text << file.rdbuf();
  return std::move(text).str();
}

std::set<std::string> filesOf(const fs::path &folder) {
  std::set<std::string> files;
  for (const auto &entry : fs::recursive_directory_iterator(folder)) {
    if (entry.is_regular_file()) {
      files.insert(fs::relative(entry.path(), folder).string());
    }
  }
  return files;
}

// Keeps the published map, as bench_slam does.
class MapOutput final : public mslam::replay::SilentOutput {
public:
  void updateMapIncrement(mslam::PointCloud increment) override {
    chunks.push_back(
        std::make_shared<const mslam::PointCloud>(std::move(increment)));
  }
  void updateMapIncrement(
      std::shared_ptr<const mslam::PointCloud> increment) override {
    chunks.push_back(std::move(increment));
  }
  void reset() override { chunks.clear(); }

  std::vector<std::shared_ptr<const mslam::PointCloud>> chunks;
};

// The run's configuration: the file's, without the translation deskew.
const std::vector<mslam::ConfigOverride> k_overrides = {
    {"preprocessor.deskew_translation", false, "command line"}};

mslam::RunSource recordingSource(const fs::path &recording = k_recording) {
  return {.live = false,
          .name = recording.string(),
          .hash = mslam::fnv1a64HexOfFile(recording)};
}

const mslam::RunSource k_live_source = {
    .live = true, .name = "test", .hash = {}};

// What a replay reads and how it is run.
struct ReplayPlan {
  fs::path recording = k_recording;
  /// What the folder says of its source; empty: the recording file.
  std::optional<mslam::RunSource> source = {};
  /// Scan (1-based) before which the run is switched to localization; 0: none.
  std::size_t localize_at = 0;
  bool with_frames = false;
};

// Replays into `folder` and writes the loose map and trajectory beside it.
void saveReplay(
    const fs::path &folder,
    const std::vector<mslam::ConfigOverride> &overrides = k_overrides,
    const ReplayPlan &plan = {}) {
  const std::string text = mslam::readConfigText(k_config);
  const auto config =
      mslam::parseConfig(text, k_config.parent_path(), overrides);
  auto logger = spdlog::default_logger();
  logger->set_level(spdlog::level::off);
  mslam::Slam slam(logger, config, mslam::replay::makeMappingMap(config));
  MapOutput output;
  mslam::SlamPipeline pipeline(slam, config, logger, output);
  const mslam::ConfigSource source = {
      .path = k_config.string(), .text = text, .overrides = overrides};
  std::size_t scans = 0;
  mslam::replay::replayThroughPipeline(
      pipeline, plan.recording,
      [&](const mslam::Scan &scan) {
        if (++scans == plan.localize_at) {
          EXPECT_TRUE(
              pipeline.setMode(mslam::SlamMode::Localization).switched());
        }
        pipeline.processSyncedScan(scan);
        return true;
      },
      plan.with_frames);

  const mslam::RunData run = mslam::collectRun(
      pipeline, config, source,
      plan.source ? *plan.source : recordingSource(plan.recording));
  mslam::RunWriter writer(folder);
  writer.save(run);

  std::ofstream map(folder.string() + ".ply", std::ios::binary);
  const auto start = mslam::startConfiguration(config, pipeline);
  mslam::writeMapFile(map, folder.string() + ".ply", output.chunks,
                      start.map_parameters,
                      mslam::mapProvenanceComments(
                          start, plan.recording.string(), k_config.string()));
  std::ofstream tum(folder.string() + ".tum");
  mslam::writeTrajectoryFile(
      tum, folder.string() + ".tum",
      mslam::describeTumExport(config, k_config.string(), pipeline),
      mslam::resolveTrajectory(pipeline.scanRecords(),
                               pipeline.backendResult().get()));
}

// A recording as the live program's sensors. Each run takes the samples of a
// run from the start of the recording, through a playback driver of its own:
// made when the run registers for the IMU, which the stopped program does not.
class LiveSensors final : public msensor::ILidar, public msensor::IImu {
public:
  explicit LiveSensors(fs::path recording) : recording_(std::move(recording)) {}

  void init() override {}
  void startSampling() override {}
  void stopSampling() override {}
  void setScanCallback(ScanCallback callback) override {
    if (!callback) {
      stop();
    }
    scan_callback_ = std::move(callback);
  }
  void setImuCallback(ImuCallback callback) override {
    if (!callback) {
      stop();
      return;
    }
    std::lock_guard lock(mutex_);
    emitted_ = 0;
    driver_ = std::make_unique<msensor::RecordingSensorDriver>(recording_, 0.0);
    driver_->setScanCallback(
        [this, scan = scan_callback_](msensor::Scan3DI data) {
          if (!data.points.empty()) {
            emitted_.fetch_add(1); // the loop skips empty scans
          }
          scan(std::move(data));
        });
    driver_->setImuCallback(std::move(callback));
    driver_->setRecordedFrameCallback(
        [this](const sensors::CameraStreamReply &frame) {
          camera.publish(msensor::fromProtobuf(frame));
        });
    driver_->startSampling();
  }

  /// True once a run has the whole recording; @p processed scans of it.
  bool done(std::size_t processed) const {
    std::lock_guard lock(mutex_);
    return driver_ && driver_->isFinished() && processed == emitted_;
  }

  msensor::Topic<msensor::CameraFrame> camera;

private:
  void stop() {
    std::lock_guard lock(mutex_);
    driver_.reset();
  }

  const fs::path recording_;
  ScanCallback scan_callback_;
  mutable std::mutex mutex_;
  std::unique_ptr<msensor::RecordingSensorDriver> driver_;
  std::atomic<std::size_t> emitted_{0};
};

// Counts the scans of the runs; the empty ones between runs are not.
class RunScans final : public mslam::replay::SilentOutput {
public:
  void updateTransformedScan(mslam::PointCloud scan) override {
    count.fetch_add(scan.empty() ? 0 : 1);
  }
  std::atomic<std::size_t> count{0};
};

// The live program over a recording, with the run folders in `runs`.
class LiveProgram {
public:
  LiveProgram(const fs::path &recording, const fs::path &runs,
              std::size_t localize_at = 0) {
    const std::string text = mslam::readConfigText(k_config);
    auto config = mslam::parseConfig(text, k_config.parent_path(), k_overrides);
    config.runs_folder = runs.string();
    runs_folder_ = runs;
    sensors_ = std::make_shared<LiveSensors>(recording);
    mslam::LiveRunsOptions options;
    options.camera = [this] { return sensors_->camera.subscribe(100'000); };
    options.runner.max_imu_wait = mslam::integration::k_max_imu_wait;
    options.runner.input.overflow = mslam::SensorOverflow::Block;
    // A queue that blocks has to hold the longest burst of scans without an IMU
    // sample between them (three, after a network stall, in the camera
    // recording), or the samples the first one waits for never get through.
    options.runner.input.max_queued_scans = 8;
    options.runner.before_scan = [this, localize_at](std::size_t next) {
      if (next == localize_at) {
        EXPECT_TRUE(
            runs_->requestSetMode(mslam::SlamMode::Localization).has_value());
      }
    };
    auto logger = spdlog::default_logger();
    logger->set_level(spdlog::level::off);
    runs_ = std::make_unique<mslam::LiveRuns>(
        config,
        mslam::ConfigSource{
            .path = k_config.string(), .text = text, .overrides = k_overrides},
        k_live_source, sensors_, sensors_, output_, logger, std::move(options));
    thread_ = std::thread([this] { runs_->run(stop_); });
  }
  ~LiveProgram() {
    stop_.store(true);
    thread_.join();
  }

  /// One run over the whole recording, from Start to Saved; its folder.
  fs::path record() {
    const std::size_t before = output_.count;
    runs_->startRun(/*raw_data=*/true, /*prefix=*/{});
    const auto deadline =
        std::chrono::steady_clock::now() + mslam::integration::k_watchdog;
    const auto wait = [&deadline](const auto &predicate) {
      while (!predicate() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      return predicate();
    };
    EXPECT_TRUE(wait([&] { return sensors_->done(output_.count - before); }));
    runs_->stopRun();
    EXPECT_TRUE(wait([&] {
      const auto state = runs_->runStatus().state;
      return state == mslam::RunState::Saved ||
             state == mslam::RunState::Failed;
    }));
    const mslam::RunStatus status = runs_->runStatus();
    EXPECT_EQ(status.state, mslam::RunState::Saved);
    EXPECT_EQ(status.message, "");
    return runs_folder_ / status.folder;
  }

private:
  fs::path runs_folder_;
  std::shared_ptr<LiveSensors> sensors_;
  RunScans output_;
  std::unique_ptr<mslam::LiveRuns> runs_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

// The LiDAR and IMU entries of a recording, in order.
std::vector<std::string> sensorEntries(const fs::path &recording) {
  msensor::ScanPlayer player{recording};
  std::vector<std::string> entries;
  while (player.next()) {
    const auto &entry = player.getLastEntry();
    if (entry.entry_case() == sensors::RecordingEntry::kScan ||
        entry.entry_case() == sensors::RecordingEntry::kImu) {
      entries.push_back(entry.SerializeAsString());
    }
  }
  return entries;
}

void expectSameFolder(const fs::path &a, const fs::path &b) {
  auto files = filesOf(a);
  auto others = filesOf(b);
  // A replay stores no raw data.
  files.erase(mslam::kRunRecordingFile);
  others.erase(mslam::kRunRecordingFile);
  EXPECT_EQ(files, others);
  for (const std::string &file : files) {
    EXPECT_TRUE(readFile(a / file) == readFile(b / file)) << file;
  }
}

// The poses of a localization in `map`.
std::vector<mslam::Pose3D> localize(const fs::path &map) {
  auto config = mslam::loadConfig(k_config);
  mslam::applyLocalizationOverrides(config, {.mode = std::nullopt,
                                             .map = map.string(),
                                             .initial_pose = std::nullopt});
  auto logger = spdlog::default_logger();
  logger->set_level(spdlog::level::off);
  auto loaded = mslam::loadLocalizationMap(config, *logger);
  EXPECT_EQ(loaded.start.map_path,
            (fs::is_directory(map) ? map / "map.ply" : map).string());
  mslam::Slam slam(logger, config, loaded.start.map.registrationMap());
  mslam::replay::SilentOutput output;
  mslam::SlamPipeline pipeline(slam, config, logger, output,
                               std::move(loaded.start));
  std::vector<mslam::Pose3D> poses;
  mslam::replay::replayThroughPipeline(
      pipeline, k_recording, [&](const mslam::Scan &scan) {
        pipeline.processSyncedScan(scan);
        poses.push_back(slam.getPose());
        return poses.size() < k_localized_scans;
      });
  EXPECT_EQ(pipeline.localizer()->state(), mslam::LocalizationState::Tracking);
  return poses;
}

// The points dense_cloud writes from these inputs, thinned to keep it fast.
std::string denseCloud(const mslam::SlamConfiguration &config,
                       const fs::path &trajectory, const fs::path &out,
                       const fs::path &recording = k_recording) {
  auto parameters = mslam::DenseCloudParameters::fromConfig(config);
  parameters.voxel_size = 0.05F;
  parameters.every = 8;
  mslam::PlyPointCloudWriter writer(out);
  mslam::exportDenseCloud(recording, mslam::loadTrajectory(trajectory),
                          parameters, writer, spdlog::default_logger());
  writer.finish();
  return readFile(out);
}

class SlamRunFolder : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    if (!fs::exists(k_recording) || fs::file_size(k_recording) < 1024) {
      return;
    }
    dir_ = fs::temp_directory_path() / "mslam_run_folder_integration";
    fs::remove_all(dir_);
    fs::create_directories(dir_);
    saveReplay(dir_ / "a");
    saveReplay(dir_ / "b");
  }
  static void TearDownTestSuite() {
    if (!dir_.empty()) {
      fs::remove_all(dir_);
    }
  }
  void SetUp() override {
    if (dir_.empty()) {
      GTEST_SKIP() << "Missing recording " << k_recording
                   << " (Git LFS not fetched?)";
    }
  }

  static inline fs::path dir_;
};

TEST_F(SlamRunFolder, TwoReplaysGiveTheSameFolder) {
  const auto files = filesOf(dir_ / "a");
  EXPECT_EQ(files, filesOf(dir_ / "b"));
  EXPECT_GT(files.size(), 6U);
  for (const std::string &file : files) {
    EXPECT_TRUE(readFile(dir_ / "a" / file) == readFile(dir_ / "b" / file))
        << file;
  }
}

// run.json records the override, so it differs.
TEST_F(SlamRunFolder, TheAsynchronousBackEndGivesTheSameFolder) {
  auto overrides = k_overrides;
  overrides.push_back({"pose_graph.synchronous", false, "command line"});
  ASSERT_TRUE(mslam::loadConfig(k_config).pose_graph.synchronous);
  saveReplay(dir_ / "async", overrides);
  const auto files = filesOf(dir_ / "a");
  EXPECT_EQ(files, filesOf(dir_ / "async"));
  for (const std::string &file : files) {
    if (file != "run.json") {
      EXPECT_TRUE(readFile(dir_ / "a" / file) ==
                  readFile(dir_ / "async" / file))
          << file;
    }
  }
}

// The live program's run of the recording, then what its folder holds.
TEST_F(SlamRunFolder, ALiveRunIsTheReplayOfItsRawData) {
  LiveProgram program(k_recording, dir_ / "live");
  const fs::path first = program.record();
  const fs::path raw = first / mslam::kRunRecordingFile;
  EXPECT_TRUE(sensorEntries(raw) == sensorEntries(k_recording));

  saveReplay(dir_ / "replayed", k_overrides,
             {.recording = raw, .source = k_live_source});
  expectSameFolder(first, dir_ / "replayed");

  const auto info = mslam::openRun(first);
  const auto config = mslam::loadRunConfiguration(first, info);
  const std::string cloud =
      denseCloud(config, first / "trajectory.tum", dir_ / "raw.ply", raw);
  EXPECT_GT(cloud.size(), 100'000U);
  EXPECT_TRUE(cloud == denseCloud(config, first / "trajectory.tum",
                                  dir_ / "source.ply", k_recording));

  // A second Start on the same data is the same run again.
  const fs::path second = program.record();
  EXPECT_NE(first, second);
  EXPECT_EQ(filesOf(first), filesOf(second));
  for (const std::string &file : filesOf(first)) {
    EXPECT_TRUE(readFile(first / file) == readFile(second / file)) << file;
  }
}

TEST_F(SlamRunFolder, ASwitchedLiveRunIsOneFolderWithBothParts) {
  constexpr std::size_t kSwitch = 900;
  LiveProgram program(k_recording, dir_ / "switched", kSwitch);
  const fs::path folder = program.record();
  const auto info = mslam::openRun(folder);
  ASSERT_EQ(info.modes.size(), 2U);
  EXPECT_EQ(info.modes[1].mode, mslam::SlamMode::Localization);

  saveReplay(dir_ / "switched_replay", k_overrides,
             {.recording = folder / mslam::kRunRecordingFile,
              .source = k_live_source,
              .localize_at = kSwitch});
  expectSameFolder(folder, dir_ / "switched_replay");
}

TEST_F(SlamRunFolder, TheImagesOfALiveRunAreThoseOfItsReplay) {
  const fs::path with_camera =
      k_source_dir / "test/data/living-room-with-camera.pbscan";
  if (!fs::exists(with_camera) || fs::file_size(with_camera) < 1024) {
    GTEST_SKIP() << "Missing recording " << with_camera;
  }
  LiveProgram program(with_camera, dir_ / "camera");
  const fs::path folder = program.record();
  EXPECT_GT(mslam::openRun(folder).counts.images, 0U);
  saveReplay(dir_ / "camera_replay", k_overrides,
             {.recording = folder / mslam::kRunRecordingFile,
              .source = k_live_source,
              .with_frames = true});
  expectSameFolder(folder, dir_ / "camera_replay");
}

TEST_F(SlamRunFolder, ItsMapAndTrajectoryAreTheLooseFiles) {
  EXPECT_TRUE(readFile(dir_ / "a" / "map.ply") == readFile(dir_ / "a.ply"));
  EXPECT_TRUE(readFile(dir_ / "a" / "trajectory.tum") ==
              readFile(dir_ / "a.tum"));
  const auto info = mslam::openRun(dir_ / "a");
  EXPECT_GT(info.counts.keyframes, 0U);
  EXPECT_GT(info.counts.loop_closures, 0U);
  EXPECT_EQ(info.counts.odometry_edges + 1, info.counts.keyframes);
}

TEST_F(SlamRunFolder, LocalizingInTheFolderIsLocalizingInItsMap) {
  const auto from_folder = localize(dir_ / "a");
  const auto from_ply = localize(dir_ / "a" / "map.ply");
  EXPECT_TRUE(from_folder == from_ply);
}

TEST_F(SlamRunFolder, TheMapsNormalsChangeNoPose) {
  const auto file =
      mslam::readPlyPointCloudWithComments(dir_ / "a" / "map.ply");
  ASSERT_EQ(file.normals.size(), file.cloud.size());
  const fs::path plain = dir_ / "without_normals.ply";
  mslam::writePlyPointCloud(plain, file.cloud, file.comments);
  ASSERT_TRUE(mslam::readPlyPointCloudWithComments(plain).normals.empty());
  EXPECT_TRUE(localize(dir_ / "a" / "map.ply") == localize(plain));
}

TEST_F(SlamRunFolder, TheDenseCloudOfTheFolderIsThatOfTheLooseFiles) {
  const auto info = mslam::openRun(dir_ / "a");
  EXPECT_TRUE(mslam::checkRecording(info, k_recording));
  const std::string from_folder =
      denseCloud(mslam::loadRunConfiguration(dir_ / "a", info),
                 dir_ / "a" / "trajectory.tum", dir_ / "folder.ply");
  // The loose form, with `--deskew-translation off`.
  auto config = mslam::loadConfig(k_config);
  ASSERT_TRUE(config.preprocessor.deskew_translation);
  config.preprocessor.deskew_translation = false;
  const std::string from_files =
      denseCloud(config, dir_ / "a.tum", dir_ / "files.ply");
  EXPECT_GT(from_folder.size(), 100'000U);
  EXPECT_TRUE(from_folder == from_files);
}

} // namespace
