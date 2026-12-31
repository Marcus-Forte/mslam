// LiveRuns: stopped until Start, one folder per run, saved at Stop.

#include "SyntheticScene.hh"

#include "mslam/slam/PlyIO.hh"
#include "mslam/slam/live/LiveRuns.hh"
#include "mslam/slam/run/RunFolder.hh"

#include <gtest/gtest.h>
#include <spdlog/logger.h>

#include <atomic>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

namespace {

using namespace std::chrono_literals;
namespace fs = std::filesystem;

constexpr std::uint64_t kScanBaseNs = 1'000'000'000ULL;
constexpr std::uint64_t kScanPeriodNs = 100'000'000ULL;
constexpr std::uint64_t kImuPeriodNs = 5'000'000ULL;

/// Polls, up to a time that only a failure reaches.
template <class Predicate> bool eventually(Predicate predicate) {
  const auto deadline = std::chrono::steady_clock::now() + 20s;
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(1ms);
  }
  return false;
}

class FakeSensors final : public msensor::ILidar, public msensor::IImu {
public:
  void init() override {}
  void startSampling() override {}
  void stopSampling() override {}
  void setScanCallback(ScanCallback callback) override {
    std::lock_guard lock(mutex_);
    lidar_registrations += callback ? 1 : 0;
    scan_callback_ = std::move(callback);
  }
  void setImuCallback(ImuCallback callback) override {
    std::lock_guard lock(mutex_);
    imu_registrations += callback ? 1 : 0;
    imu_callback_ = std::move(callback);
  }
  void pushScan(const mslam::Scan &scan) {
    std::lock_guard lock(mutex_);
    if (scan_callback_) {
      scan_callback_(scan);
    }
  }
  void pushImu(const msensor::IMUData &imu) {
    std::lock_guard lock(mutex_);
    if (imu_callback_) {
      imu_callback_(imu);
    }
  }

  std::atomic<int> lidar_registrations{0};
  std::atomic<int> imu_registrations{0};

private:
  std::mutex mutex_;
  ScanCallback scan_callback_;
  ImuCallback imu_callback_;
};

class FakeOutput final : public mslam::ISlamOutput {
public:
  void updatePose(const mslam::Pose3D &pose) override {
    std::lock_guard lock(mutex_);
    last_pose = pose;
  }
  void updateTransformedScan(mslam::PointCloud scan) override {
    std::lock_guard lock(mutex_);
    scans += scan.empty() ? 0 : 1;
    last_scan = std::move(scan);
  }
  void updateMapIncrement(mslam::PointCloud increment) override {
    std::lock_guard lock(mutex_);
    map_points += increment.size();
  }
  void updateGraphStatus(const mslam::GraphStatus &status) override {
    std::lock_guard lock(mutex_);
    graph = status;
  }
  void updateMode(mslam::SlamMode value) override {
    std::lock_guard lock(mutex_);
    mode = value;
  }
  void
  updateLocalizationStatus(const mslam::LocalizationStatus &status) override {
    std::lock_guard lock(mutex_);
    state = status.state;
  }
  void reset() override {
    std::lock_guard lock(mutex_);
    ++resets;
    map_points = 0;
  }
  void clearMap() override {
    std::lock_guard lock(mutex_);
    map_points = 0;
  }

  template <class Read> auto read(Read read) {
    std::lock_guard lock(mutex_);
    return read(*this);
  }

  int scans = 0;
  int resets = 0;
  std::size_t map_points = 0;
  mslam::PointCloud last_scan;
  mslam::Pose3D last_pose = mslam::Pose3D::Zero();
  mslam::GraphStatus graph;
  mslam::SlamMode mode = mslam::SlamMode::Mapping;
  mslam::LocalizationState state = mslam::LocalizationState::Initializing;

private:
  std::mutex mutex_;
};

mslam::Scan roomScan(int index) {
  mslam::Scan scan;
  scan.header.timestamp =
      kScanBaseNs + static_cast<std::uint64_t>(index) * kScanPeriodNs;
  scan.header.sequence_number = static_cast<std::uint64_t>(index);
  scan.points = test::sampleRoom(100.0F, 1);
  return scan;
}

mslam::SlamConfiguration testConfig(const fs::path &runs_folder) {
  mslam::SlamConfiguration config;
  config.with_imu = false;
  config.with_lidar = true;
  config.preprocessor.voxel_size = 0.1F;
  config.map_parameters.resolution = 0.1F;
  config.map_parameters.max_points_per_voxel = 5;
  config.parameters.max_correspondence_distance = 0.3F;
  config.runs_folder = runs_folder.string();
  return config;
}

mslam::SlamConfiguration localizationConfig(const fs::path &runs_folder,
                                            const fs::path &map) {
  auto config = testConfig(runs_folder);
  config.mode = mslam::SlamMode::Localization;
  config.localization.map = map.string();
  config.localization.init_scans = 3;
  config.localization.still_motion_samples = 3;
  config.with_imu = true;
  config.imu_acceleration_scale = 1.0;
  // The room scan spans exactly the scan period at this rate.
  config.preprocessor.points_per_second =
      static_cast<unsigned int>((roomScan(0).points.size() - 1) * 10);
  return config;
}

mslam::SlamConfiguration withPoseGraph(mslam::SlamConfiguration config) {
  config.strategy = mslam::SlamStrategy::PoseGraph;
  config.pose_graph.synchronous = true;
  config.pose_graph.mini_map_voxel_size = config.map_parameters.resolution;
  config.pose_graph.max_points_per_voxel =
      config.map_parameters.max_points_per_voxel;
  return config;
}

/// The files of a folder, by name.
std::map<std::string, std::string> filesOf(const fs::path &folder) {
  std::map<std::string, std::string> files;
  for (const auto &entry : fs::recursive_directory_iterator(folder)) {
    if (entry.is_regular_file()) {
      std::ifstream file(entry.path(), std::ios::binary);
      std::ostringstream bytes;
      bytes << file.rdbuf();
      files[fs::relative(entry.path(), folder).string()] = bytes.str();
    }
  }
  return files;
}

const mslam::ConfigSource k_source = {
    .path = "a.jsonc", .text = "{}\n", .overrides = {}};
const mslam::RunSource k_run_source = {
    .live = true, .name = "test", .hash = {}};

/// LiveRuns over fake sensors. Scans are fed one at a time, as the sensor input
/// keeps only the newest.
struct Harness {
  explicit Harness(mslam::SlamConfiguration config_in)
      : config(std::move(config_in)) {
    mslam::LiveRunsOptions options;
    options.runner.before_scan = [this](std::size_t next) {
      if (next == throw_at.load()) {
        throw std::runtime_error("broken scan");
      }
    };
    options.runner.max_imu_wait = 10s;
    runs = std::make_unique<mslam::LiveRuns>(
        config, k_source, k_run_source, sensors, sensors, output,
        std::make_shared<spdlog::logger>("silent"), std::move(options));
  }
  ~Harness() { end(); }

  void start() {
    thread = std::thread([this] { all_saved = runs->run(stop); });
  }
  /// The program's flag.
  bool end() {
    stop.store(true);
    if (thread.joinable()) {
      thread.join();
    }
    return all_saved;
  }

  fs::path folder() const {
    return fs::path(config.runs_folder) / runs->runStatus().folder;
  }

  /// Starts a run and waits until its loop takes the sensors' data.
  void startRun(bool raw_data) {
    ASSERT_TRUE(eventually(
        [&] { return sensors->lidar_registrations == 2 * started + 1; }));
    runs->startRun(raw_data, {});
    waitForLoop();
  }
  void waitForLoop() {
    ++started;
    ASSERT_TRUE(eventually([&] {
      return sensors->lidar_registrations == 2 * started &&
             (!config.with_imu || sensors->imu_registrations == started);
    }));
    index = 0;
    next_imu = kScanBaseNs;
  }

  void pushImuUpTo(std::uint64_t end_ns) {
    for (; next_imu <= end_ns; next_imu += kImuPeriodNs) {
      msensor::IMUData imu{};
      imu.az = 9.80665F;
      imu.header.timestamp = next_imu;
      sensors->pushImu(imu);
    }
  }

  /// @p count scans, each waited for.
  void feed(int count) {
    for (int i = 0; i < count; ++i, ++index) {
      const int before = output.read([](const auto &o) { return o.scans; });
      pushImuUpTo(kScanBaseNs +
                  static_cast<std::uint64_t>(index + 1) * kScanPeriodNs +
                  kImuPeriodNs);
      sensors->pushScan(roomScan(index));
      ASSERT_TRUE(eventually([&] {
        return output.read([](const auto &o) { return o.scans; }) > before;
      }));
    }
  }

  /// Waits for the run's end and returns its status.
  mslam::RunStatus waitForEnd() {
    EXPECT_TRUE(eventually([&] {
      const auto state = runs->runStatus().state;
      return state == mslam::RunState::Saved ||
             state == mslam::RunState::Failed;
    }));
    return runs->runStatus();
  }

  mslam::SlamConfiguration config;
  std::shared_ptr<FakeSensors> sensors = std::make_shared<FakeSensors>();
  FakeOutput output;
  std::atomic<std::size_t> throw_at{0};
  std::unique_ptr<mslam::LiveRuns> runs;
  std::atomic<bool> stop{false};
  bool all_saved = false;
  int started = 0;
  int index = 0;
  std::uint64_t next_imu = kScanBaseNs;
  std::thread thread;
};

class LiveRunsTest : public ::testing::Test {
protected:
  void SetUp() override {
    dir_ = fs::temp_directory_path() /
           ("mslam_live_" + std::to_string(::getpid()) + "_" +
            ::testing::UnitTest::GetInstance()->current_test_info()->name());
    fs::remove_all(dir_);
    fs::create_directories(dir_);
    runs_ = dir_ / "runs";
  }
  void TearDown() override { fs::remove_all(dir_); }

  fs::path roomMap() const {
    const fs::path map = dir_ / "room.ply";
    mslam::writePlyPointCloud(map, test::sampleRoom(400.0F, 1));
    return map;
  }

  fs::path dir_;
  fs::path runs_;
};

void expectNothingRunning(FakeOutput &output, mslam::SlamStrategy strategy) {
  output.read([&](const auto &o) {
    EXPECT_GT(o.resets, 0);
    EXPECT_EQ(o.map_points, 0U);
    EXPECT_EQ(o.last_pose, mslam::Pose3D::Zero());
    EXPECT_EQ(o.graph.strategy, strategy);
    EXPECT_EQ(o.graph.keyframes, 0U);
    EXPECT_EQ(o.graph.graph_version, 0U);
    return 0;
  });
}

TEST_F(LiveRunsTest, WaitsForStartAndPublishesTheRawScansOnly) {
  Harness h(testConfig(runs_));
  expectNothingRunning(h.output, mslam::SlamStrategy::Odometry);
  h.start();
  ASSERT_TRUE(eventually([&] { return h.sensors->lidar_registrations == 1; }));

  auto scan = roomScan(0);
  const std::size_t valid = scan.points.size();
  scan.points.emplace_back(0.0F, 0.0F, 0.0F, 0.0F); // a miss
  h.sensors->pushScan(scan);
  ASSERT_TRUE(eventually([&] {
    return h.output.read([](const auto &o) { return o.scans; }) == 1;
  }));
  h.output.read([&](const auto &o) {
    EXPECT_EQ(o.last_scan.size(), valid);
    EXPECT_EQ(o.last_scan.front().x, scan.points.front().x);
    EXPECT_EQ(o.map_points, 0U);
    EXPECT_EQ(o.last_pose, mslam::Pose3D::Zero());
    return 0;
  });
  EXPECT_EQ(h.runs->runStatus().state, mslam::RunState::Stopped);
  EXPECT_TRUE(h.end());
  EXPECT_TRUE(!fs::exists(runs_) || fs::is_empty(runs_));
}

// Without run() nothing takes the start: every step is seen.
TEST_F(LiveRunsTest, StartHasTheFolderAtOnceAndStopIsNotLost) {
  Harness h(testConfig(runs_));
  h.runs->startRun(false, {});
  const mslam::RunStatus running = h.runs->runStatus();
  EXPECT_EQ(running.state, mslam::RunState::Running);
  ASSERT_FALSE(running.folder.empty());
  EXPECT_TRUE(fs::is_directory(runs_ / running.folder));
  EXPECT_THROW(h.runs->startRun(false, {}), std::runtime_error);
  EXPECT_FALSE(h.runs->requestSetMode(mslam::SlamMode::Localization));

  h.runs->stopRun();
  EXPECT_EQ(h.runs->runStatus().state, mslam::RunState::Saving);
  try {
    h.runs->startRun(false, {});
    ADD_FAILURE() << "a start while saving";
  } catch (const std::runtime_error &error) {
    EXPECT_STREQ(error.what(), "the last run is still being saved");
  }

  // The program ending: the accepted run is still run, and ends at once.
  h.stop.store(true);
  EXPECT_FALSE(h.runs->run(h.stop));
  const mslam::RunStatus failed = h.runs->runStatus();
  EXPECT_EQ(failed.state, mslam::RunState::Failed);
  EXPECT_EQ(failed.message, "no scan has a pose, so there is nothing to save");
  EXPECT_FALSE(fs::exists(runs_ / running.folder));
}

TEST_F(LiveRunsTest, OfTwoStartsAtOnceOneIsTaken) {
  for (int round = 0; round < 20; ++round) {
    SCOPED_TRACE(round);
    fs::remove_all(runs_);
    Harness h(testConfig(runs_));
    std::atomic<int> waiting{2};
    std::atomic<int> accepted{0};
    const auto start = [&] {
      --waiting;
      while (waiting.load() > 0) {
      }
      try {
        h.runs->startRun(false, {});
        ++accepted;
      } catch (const std::runtime_error &) {
      }
    };
    std::thread other(start);
    start();
    other.join();
    EXPECT_EQ(accepted.load(), 1);
    const auto folders =
        std::distance(fs::directory_iterator(runs_), fs::directory_iterator());
    EXPECT_EQ(folders, 1);
    EXPECT_TRUE(fs::is_directory(runs_ / h.runs->runStatus().folder));
  }
}

TEST_F(LiveRunsTest, WithoutARunStopAndTheRequestsDoNothing) {
  Harness h(testConfig(runs_));
  h.runs->stopRun();
  EXPECT_EQ(h.runs->runStatus().state, mslam::RunState::Stopped);
  EXPECT_FALSE(h.runs->requestSetPose({}, true));
  EXPECT_FALSE(h.runs->requestSetMode(mslam::SlamMode::Localization));
  ASSERT_TRUE(h.runs->modeSwitchUnavailable()); // no IMU
  EXPECT_NE(h.runs->modeSwitchUnavailable()->find("IMU"), std::string::npos);
  auto config = localizationConfig(runs_, roomMap());
  EXPECT_FALSE(Harness(config).runs->modeSwitchUnavailable());
}

TEST_F(LiveRunsTest, StopSavesTheRunAndTheNextStartIsAFreshOne) {
  Harness h(withPoseGraph(testConfig(runs_)));
  h.start();
  std::vector<fs::path> folders;
  for (int run = 0; run < 2; ++run) {
    SCOPED_TRACE(run);
    h.startRun(true);
    const auto id = h.runs->requestSetMode(mslam::SlamMode::Mapping);
    EXPECT_EQ(id, 1U); // ids start again with every run
    h.feed(14);
    h.runs->stopRun();
    const mslam::RunStatus status = h.waitForEnd();
    ASSERT_EQ(status.state, mslam::RunState::Saved) << status.message;
    EXPECT_TRUE(status.raw_data);
    EXPECT_EQ(status.message, "");
    folders.push_back(h.folder());
    EXPECT_EQ(mslam::openRun(folders.back()).counts.poses, 14U);
    expectNothingRunning(h.output, mslam::SlamStrategy::PoseGraph);
    EXPECT_FALSE(h.runs->requestSetMode(mslam::SlamMode::Mapping));
  }
  EXPECT_TRUE(h.end());
  EXPECT_NE(folders[0], folders[1]);
  EXPECT_TRUE(fs::exists(folders[0] / mslam::kRunRecordingFile));
  EXPECT_EQ(filesOf(folders[0]), filesOf(folders[1]));
}

TEST_F(LiveRunsTest, WithoutRawDataThereIsNoRecording) {
  Harness h(testConfig(runs_));
  h.start();
  h.startRun(false);
  h.feed(3);
  h.runs->stopRun();
  const mslam::RunStatus status = h.waitForEnd();
  ASSERT_EQ(status.state, mslam::RunState::Saved) << status.message;
  EXPECT_FALSE(status.raw_data);
  EXPECT_FALSE(fs::exists(h.folder() / mslam::kRunRecordingFile));
}

TEST_F(LiveRunsTest, TheProgramsEndSavesTheRunGoingOn) {
  Harness h(testConfig(runs_));
  h.start();
  h.startRun(false);
  h.feed(3);
  EXPECT_TRUE(h.end());
  EXPECT_EQ(h.runs->runStatus().state, mslam::RunState::Saved);
  EXPECT_EQ(mslam::openRun(h.folder()).counts.poses, 3U);
}

TEST_F(LiveRunsTest, ARunCanBeStartedInAGivenFolder) {
  Harness h(testConfig({}));
  h.runs->startRunIn(std::make_unique<mslam::RunWriter>(dir_ / "given"));
  EXPECT_EQ(h.runs->runStatus().folder, "given");
  h.start();
  // There is no stopped state before this run.
  ASSERT_TRUE(eventually([&] { return h.sensors->lidar_registrations == 1; }));
  h.feed(3);
  EXPECT_TRUE(h.end());
  EXPECT_EQ(mslam::openRun(dir_ / "given").counts.poses, 3U);
  EXPECT_TRUE(fs::exists(dir_ / "given" / mslam::kRunRecordingFile));
}

TEST_F(LiveRunsTest, TheFolderIsNamedAfterThePrefixAndTheTime) {
  const std::string time = R"(_\d{4}-\d\d-\d\d_\d\d-\d\d-\d\d)";
  for (const auto &[prefix, start] :
       {std::pair{"kitchen", "kitchen"},
        {"", "scan"},
        {"K\u00fcche-c\u00f4modo", "K\u00fcche-c\u00f4modo"}}) {
    Harness h(testConfig(runs_));
    h.runs->startRun(false, prefix);
    const std::string folder = h.runs->runStatus().folder;
    EXPECT_TRUE(std::regex_match(folder, std::regex(start + time))) << folder;
    EXPECT_TRUE(fs::is_directory(runs_ / folder));
  }

  fs::remove_all(runs_);
  Harness h(testConfig(runs_));
  for (const std::string &refused :
       {std::string("a/b"), std::string("../a"), std::string("a\nb"),
        std::string("a\0b", 3)}) {
    SCOPED_TRACE(refused);
    EXPECT_THROW(h.runs->startRun(false, refused), std::runtime_error);
    EXPECT_EQ(h.runs->runStatus().state, mslam::RunState::Stopped);
    EXPECT_TRUE(fs::is_empty(runs_));
  }
}

TEST_F(LiveRunsTest, ATakenFolderNameGetsANumber) {
  Harness h(testConfig(runs_));
  const std::time_t now = std::time(nullptr);
  for (std::time_t t = now; t < now + 10; ++t) {
    char name[32] = {};
    std::tm local{};
    localtime_r(&t, &local);
    std::strftime(name, sizeof name, "scan_%Y-%m-%d_%H-%M-%S", &local);
    fs::create_directories(runs_ / name);
  }
  h.runs->startRun(false, {});
  EXPECT_TRUE(h.runs->runStatus().folder.ends_with("_2"))
      << h.runs->runStatus().folder;
}

TEST_F(LiveRunsTest, WithoutARunsFolderTheRunIsNotSaved) {
  Harness h(testConfig({}));
  h.start();
  h.startRun(true);
  const mslam::RunStatus running = h.runs->runStatus();
  EXPECT_EQ(running.folder, "");
  EXPECT_FALSE(running.raw_data);
  EXPECT_NE(running.message.find("runs_folder"), std::string::npos);
  h.feed(3);
  h.runs->stopRun();
  const mslam::RunStatus status = h.waitForEnd();
  EXPECT_EQ(status.state, mslam::RunState::Failed);
  EXPECT_EQ(status.message, running.message);
  EXPECT_TRUE(h.end()); // nothing was to be saved
}

TEST_F(LiveRunsTest, AFolderThatCannotBeMadeRefusesTheStart) {
  const fs::path file = dir_ / "file";
  std::ofstream(file) << "x";
  EXPECT_THROW(Harness{testConfig(file / "runs")}, std::runtime_error);

  Harness h(testConfig(runs_));
  fs::remove_all(runs_);
  std::ofstream(runs_) << "x";
  EXPECT_THROW(h.runs->startRun(false, {}), std::runtime_error);
  EXPECT_EQ(h.runs->runStatus().state, mslam::RunState::Stopped);
  fs::remove(runs_);
  EXPECT_NO_THROW(h.runs->startRun(false, {}));
}

TEST_F(LiveRunsTest, TheLocalizationMapIsReadAtLaunchAndAtEveryStart) {
  EXPECT_THROW(Harness{localizationConfig(runs_, dir_ / "none.ply")},
               std::runtime_error);

  const fs::path map = roomMap();
  Harness h(localizationConfig(runs_, map));
  fs::remove(map);
  h.start();
  h.runs->startRun(true, {});
  const mslam::RunStatus status = h.waitForEnd();
  EXPECT_EQ(status.state, mslam::RunState::Failed);
  EXPECT_NE(status.message.find("room.ply"), std::string::npos)
      << status.message;
  EXPECT_FALSE(fs::exists(runs_ / status.folder));
  // The program goes on.
  roomMap();
  h.runs->startRun(false, {});
  EXPECT_EQ(h.runs->runStatus().state, mslam::RunState::Running);
  EXPECT_FALSE(h.end()); // no scan: not saved
}

// Scans are needed for a pose; without one the raw data is all there is.
TEST_F(LiveRunsTest, TheRawDataOfARunThatCannotBeSavedStays) {
  Harness h(localizationConfig(runs_, roomMap()));
  h.start();
  h.startRun(true);
  h.pushImuUpTo(kScanBaseNs + kScanPeriodNs);
  h.runs->stopRun();
  const mslam::RunStatus status = h.waitForEnd();
  EXPECT_EQ(status.state, mslam::RunState::Failed);
  EXPECT_EQ(status.message, "no scan has a pose, so there is nothing to save; "
                            "the raw data is in " +
                                status.folder);
  EXPECT_GT(fs::file_size(h.folder() / mslam::kRunRecordingFile), 0U);
  EXPECT_FALSE(fs::exists(h.folder() / "run.json"));
}

TEST_F(LiveRunsTest, AnExceptionEndsTheRunAndNotTheProgram) {
  Harness h(testConfig(runs_));
  h.throw_at = 3;
  h.start();
  h.startRun(true);
  h.feed(2);
  h.sensors->pushScan(roomScan(2));
  const mslam::RunStatus failed = h.waitForEnd();
  EXPECT_EQ(failed.state, mslam::RunState::Failed);
  EXPECT_EQ(failed.message, "broken scan; the raw data is in " + failed.folder);
  EXPECT_FALSE(fs::exists(h.folder() / "run.json"));
  expectNothingRunning(h.output, mslam::SlamStrategy::Odometry);

  h.throw_at = 0;
  h.startRun(false);
  h.feed(3);
  h.runs->stopRun();
  EXPECT_EQ(h.waitForEnd().state, mslam::RunState::Saved);
  EXPECT_TRUE(h.end());
}

// The strategy a viewer is told while nothing runs is that of the next run: a
// localization start sends no keyframes, also after a run that was switched to
// mapping and did.
TEST_F(LiveRunsTest, AStoppedLocalizationReportsOdometry) {
  Harness h(withPoseGraph(localizationConfig(runs_, roomMap())));
  expectNothingRunning(h.output, mslam::SlamStrategy::Odometry);
  h.start();
  h.startRun(false);
  const auto tracking = [&] {
    return h.output.read([](const auto &o) { return o.state; }) ==
           mslam::LocalizationState::Tracking;
  };
  for (int i = 0; i < 20 && !tracking(); ++i) {
    h.feed(1);
  }
  ASSERT_TRUE(tracking());
  h.feed(1); // confirms the acceptance
  ASSERT_TRUE(h.runs->requestSetMode(mslam::SlamMode::Mapping));
  h.feed(3);
  h.output.read([](const auto &o) {
    EXPECT_EQ(o.mode, mslam::SlamMode::Mapping);
    EXPECT_EQ(o.graph.strategy, mslam::SlamStrategy::PoseGraph);
    return 0;
  });
  h.runs->stopRun();
  const mslam::RunStatus status = h.waitForEnd();
  EXPECT_EQ(status.state, mslam::RunState::Saved) << status.message;
  expectNothingRunning(h.output, mslam::SlamStrategy::Odometry);
}

} // namespace
