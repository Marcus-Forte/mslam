// A saved run of a real recording (living_room_garden, pose graph): the same
// folder from two replays, the same files as the loose ones, and the same
// results from reading it back.

#include "ReplayHarness.hh"
#include "mslam/slam/DenseCloudExport.hh"
#include "mslam/slam/LocalizationMapLoader.hh"
#include "mslam/slam/MapProvenance.hh"
#include "mslam/slam/Slam.hh"
#include "mslam/slam/run/RunFolder.hh"
#include "mslam/slam/run/RunWriter.hh"
#include "mslam/utils/FileHash.hh"

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include <filesystem>
#include <fstream>
#include <memory>
#include <set>
#include <sstream>
#include <string>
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
    chunks.push_back(std::move(increment));
  }
  void updateMapIncrement(
      std::shared_ptr<const mslam::PointCloud> increment) override {
    chunks.push_back(*increment);
  }
  void reset() override { chunks.clear(); }

  std::vector<mslam::PointCloud> chunks;
};

// The run's configuration: the file's, without the translation deskew.
const std::vector<mslam::ConfigOverride> k_overrides = {
    {"preprocessor.deskew_translation", false, "command line"}};

// Replays into `folder` and writes the loose map and trajectory beside it.
void saveReplay(
    const fs::path &folder,
    const std::vector<mslam::ConfigOverride> &overrides = k_overrides) {
  const std::string text = mslam::readConfigText(k_config);
  const auto config =
      mslam::parseConfig(text, k_config.parent_path(), overrides);
  auto logger = spdlog::default_logger();
  logger->set_level(spdlog::level::off);
  mslam::Slam slam(logger, config, mslam::replay::makeMappingMap(config));
  MapOutput output;
  mslam::SlamPipeline pipeline(slam, config, logger, output);
  mslam::replay::replayThroughPipeline(pipeline, k_recording,
                                       [&pipeline](const mslam::Scan &scan) {
                                         pipeline.processSyncedScan(scan);
                                         return true;
                                       });

  mslam::RunData run = mslam::collectRun(
      pipeline, config,
      {.path = k_config.string(), .text = text, .overrides = overrides},
      {.live = false,
       .name = k_recording.string(),
       .hash = mslam::fnv1a64HexOfFile(k_recording)});
  run.map = output.chunks;
  mslam::RunWriter writer(folder);
  writer.save(run);

  std::ofstream map(folder.string() + ".ply", std::ios::binary);
  mslam::writeMapFile(map, folder.string() + ".ply", output.chunks,
                      mslam::mapProvenanceComments(config, k_recording.string(),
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
