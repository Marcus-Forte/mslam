// A saved run of a real recording (living_room_garden, pose graph): the same
// folder from two replays, the same files as the loose ones, the same results
// from reading it back, and saves while the run goes on.

#include "ReplayHarness.hh"
#include "mslam/slam/DenseCloudExport.hh"
#include "mslam/slam/LocalizationMapLoader.hh"
#include "mslam/slam/MapProvenance.hh"
#include "mslam/slam/PlyIO.hh"
#include "mslam/slam/Slam.hh"
#include "mslam/slam/run/RunFolder.hh"
#include "mslam/slam/run/RunSaver.hh"
#include "mslam/slam/run/RunWriter.hh"
#include "mslam/utils/FileHash.hh"

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <thread>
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

mslam::RunSource recordingSource() {
  return {.live = false,
          .name = k_recording.string(),
          .hash = mslam::fnv1a64HexOfFile(k_recording)};
}

// What a replay does besides saving its end.
struct ReplayPlan {
  /// Scan (1-based) -> folder the run is saved into after it, while it goes on.
  std::map<std::size_t, fs::path> saves;
  std::size_t stop_after = 0; ///< scans; 0: the whole recording
  /// The loop edges before finish(), if stop_after.
  std::size_t *loops_before_finish = nullptr;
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
  mslam::RunSaver saver(config, source, recordingSource(), logger);
  std::size_t scans = 0;
  mslam::replay::replayThroughPipeline(
      pipeline, k_recording, [&](const mslam::Scan &scan) {
        pipeline.processSyncedScan(scan);
        if (const auto save = plan.saves.find(++scans);
            save != plan.saves.end()) {
          saver.wait();
          EXPECT_TRUE(
              saver.request(std::make_unique<mslam::RunWriter>(save->second)));
          EXPECT_TRUE(saver.poll(pipeline));
        }
        if (scans != plan.stop_after) {
          return true;
        }
        *plan.loops_before_finish = pipeline.backendResult()->stats.loop_edges;
        return false;
      });
  if (const auto outcome = saver.wait()) {
    EXPECT_EQ(outcome->error, "");
  }

  const mslam::RunData run =
      mslam::collectRun(pipeline, config, source, recordingSource()).value();
  mslam::RunWriter writer(folder);
  writer.save(run);

  std::ofstream map(folder.string() + ".ply", std::ios::binary);
  const auto start = mslam::startConfiguration(config, pipeline);
  mslam::writeMapFile(map, folder.string() + ".ply", output.chunks,
                      start.map_parameters,
                      mslam::mapProvenanceComments(start, k_recording.string(),
                                                   k_config.string()));
  std::ofstream tum(folder.string() + ".tum");
  mslam::writeTrajectoryFile(
      tum, folder.string() + ".tum",
      mslam::describeTumExport(config, k_config.string(), pipeline),
      mslam::resolveTrajectory(pipeline.scanRecords(),
                               pipeline.backendResult().get()));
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
                       const fs::path &trajectory, const fs::path &out) {
  auto parameters = mslam::DenseCloudParameters::fromConfig(config);
  parameters.voxel_size = 0.05F;
  parameters.every = 8;
  mslam::PlyPointCloudWriter writer(out);
  mslam::exportDenseCloud(k_recording, mslam::loadTrajectory(trajectory),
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

void expectSameFolder(const fs::path &a, const fs::path &b,
                      const std::string &except = {}) {
  const auto files = filesOf(a);
  EXPECT_EQ(files, filesOf(b));
  for (const std::string &file : files) {
    if (file != except) {
      EXPECT_TRUE(readFile(a / file) == readFile(b / file)) << file;
    }
  }
}

TEST_F(SlamRunFolder, SavesLeaveTheRunAsItIs) {
  // One of them while seeding.
  saveReplay(dir_ / "saved", k_overrides,
             {.saves = {{5, dir_ / "seeding"},
                        {300, dir_ / "early"},
                        {900, dir_ / "late"}}});
  expectSameFolder(dir_ / "a", dir_ / "saved");
  EXPECT_EQ(mslam::openRun(dir_ / "seeding").counts.poses, 5U);
  EXPECT_EQ(mslam::openRun(dir_ / "early").counts.poses, 300U);
  EXPECT_EQ(mslam::openRun(dir_ / "late").counts.poses, 900U);
}

TEST_F(SlamRunFolder, ASaveIsTheRunStoppedAtThatScan) {
  constexpr std::size_t kScan = 950;
  // Fewer loops than by default: with those, every keyframe after the first
  // loop closes one, the open one too.
  auto overrides = k_overrides;
  overrides.push_back({"pose_graph.loop_search_radius", 0.22, "command line"});
  std::size_t loops = 0;
  saveReplay(dir_ / "stopped", overrides,
             {.saves = {{kScan, dir_ / "at"}},
              .stop_after = kScan,
              .loops_before_finish = &loops});
  const auto info = mslam::openRun(dir_ / "stopped");
  EXPECT_GT(info.counts.loop_closures, 0U);
  // Else the two may differ: the last keyframe must close no loop.
  ASSERT_EQ(info.counts.loop_closures, loops);
  expectSameFolder(dir_ / "stopped", dir_ / "at");
}

TEST_F(SlamRunFolder, TheLiveLoopWithSavesGivesTheReplaysRun) {
  auto overrides = k_overrides;
  overrides.push_back({"pose_graph.synchronous", false, "command line"});
  const std::string text = mslam::readConfigText(k_config);
  const auto config =
      mslam::parseConfig(text, k_config.parent_path(), overrides);
  auto logger = spdlog::default_logger();
  logger->set_level(spdlog::level::off);
  mslam::Slam slam(logger, config, mslam::replay::makeMappingMap(config));
  mslam::integration::CountingOutput output;
  mslam::SlamPipeline pipeline(slam, config, logger, output);
  const mslam::ConfigSource source = {
      .path = k_config.string(), .text = text, .overrides = overrides};
  mslam::RunSaver saver(config, source, recordingSource(), logger);
  std::vector<fs::path> saves;
  const auto outcome = mslam::integration::runLiveLoop(
      pipeline, config, logger, k_recording,
      [&output] { return output.processedScans(); },
      [&](mslam::SlamRunner &, std::size_t next) {
        if (next % 250 != 0) {
          return;
        }
        const fs::path folder = dir_ / ("live" + std::to_string(next));
        if (saver.request(std::make_unique<mslam::RunWriter>(folder))) {
          saves.push_back(folder);
        }
      },
      [&saver](const mslam::SlamPipeline &run) { return saver.poll(run); });
  ASSERT_TRUE(outcome.finished);
  pipeline.finish();
  // The last one can still be waiting for the back end.
  saver.poll(pipeline);
  EXPECT_GE(saves.size(), 2U);
  EXPECT_EQ(saver.wait()->error, "");
  for (const fs::path &folder : saves) {
    EXPECT_NO_THROW(mslam::openRun(folder)) << folder;
  }
  mslam::RunWriter writer(dir_ / "live");
  writer.save(
      mslam::collectRun(pipeline, config, source, recordingSource()).value());
  expectSameFolder(dir_ / "a", dir_ / "live", "run.json");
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
