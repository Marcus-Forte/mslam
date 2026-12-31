// A run saved as one folder: what the writer puts there, what the readers take
// back and refuse, and that the recorded overrides give the run's
// configuration again.
#include "PipelineReplay.hh"
#include "bench_slam_options.hh"

#include "camera.pb.h"
#include "msensor/file/file.hh"
#include "msensor/recorder/scan_recorder.hh"

#include "mslam/slam/MapProvenance.hh"
#include "mslam/slam/PlyIO.hh"
#include "mslam/slam/dense/DenseCloudInputs.hh"
#include "mslam/slam/run/RunFolder.hh"
#include "mslam/slam/run/RunWriter.hh"
#include "mslam/utils/BuildInfo.hh"
#include "mslam/utils/FileHash.hh"

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

namespace {

namespace fs = std::filesystem;

std::string readFile(const fs::path &path) {
  std::ifstream file(path, std::ios::binary);
  std::ostringstream text;
  text << file.rdbuf();
  return std::move(text).str();
}

void writeFile(const fs::path &path, const std::string &text) {
  std::ofstream file(path, std::ios::binary | std::ios::trunc);
  file << text;
}

// The message of the error @p action throws.
std::string errorOf(const std::function<void()> &action) {
  try {
    action();
  } catch (const std::exception &error) {
    return error.what();
  }
  return "(no error)";
}

mslam::PointCloud cloud(float x, std::size_t points) {
  mslam::PointCloud out;
  for (std::size_t i = 0; i < points; ++i) {
    out.emplace_back(x, static_cast<float>(i), 0.5F, 7.0F);
  }
  return out;
}

Eigen::Affine3d pose(double x) {
  Eigen::Affine3d out = Eigen::Affine3d::Identity();
  out.translation() = Eigen::Vector3d(x, -2.0, 0.5);
  return out;
}

class RunFolderTest : public ::testing::Test {
protected:
  void SetUp() override {
    dir_ =
        fs::temp_directory_path() /
        ("mslam_run_" +
         std::string(
             ::testing::UnitTest::GetInstance()->current_test_info()->name()));
    fs::remove_all(dir_);
    fs::create_directories(dir_);
  }
  void TearDown() override { fs::remove_all(dir_); }

  // Two keyframes, the second with an image, an odometry and a loop edge.
  mslam::RunData runData() const {
    mslam::RunData run;
    run.info.commit = "0123";
    run.info.config_path = "cfg/a.jsonc";
    run.info.overrides = {{"slam.strategy", "pose_graph", "command line"},
                          {"slam.num_threads", 4, "command line"}};
    run.info.source = {
        .live = false, .name = "rec.pbscan", .hash = "00000000000000ab"};
    run.info.strategy = mslam::SlamStrategy::PoseGraph;
    run.info.map_frame = true;
    run.info.modes = {{mslam::SlamMode::Mapping, 1'764'000'000'123'456'789},
                      {mslam::SlamMode::Localization, std::nullopt}};
    run.info.loaded_map = {"runs/a/map.ply", "0123456789abcdef"};
    run.config_text = "{ // the bytes of the file\r\n}\n";
    run.trajectory = {{1'764'000'000'123'456'789, pose(1.0)},
                      {1'764'000'000'223'456'789, pose(2.0)}};
    run.has_map = true;
    run.map_comments = {"mslam frame = map"};
    run.map = map_;

    auto frame = std::make_shared<msensor::CameraFrame>();
    frame->header.timestamp = 1'764'000'000'200'000'001ULL;
    frame->jpeg = {0xff, 0xd8, 0x00, 0xff, 0xd9};
    run.graph.keyframes = {
        {.stamp_ns = 1'764'000'000'123'456'789,
         .pose = pose(1.0),
         .view = std::make_shared<const mslam::PointCloud>(cloud(1.0F, 3)),
         .image = nullptr},
        {.stamp_ns = 1'764'000'000'223'456'789,
         .pose = pose(2.0),
         .view = nullptr,
         .image = frame}};
    mslam::PoseEdge odometry;
    odometry.from = 0;
    odometry.to = 1;
    odometry.measured = pose(1.0);
    mslam::PoseEdge loop = odometry;
    loop.kind = mslam::EdgeKind::Loop;
    loop.verify_rms = 0.0125;
    loop.verify_matched_fraction = 0.875;
    run.graph.edges = {odometry, loop};
    return run;
  }

  fs::path save(const mslam::RunData &run, const char *name = "run") const {
    mslam::RunWriter writer(dir_ / name);
    writer.save(run);
    return writer.folder();
  }

  fs::path dir_;
  std::vector<std::shared_ptr<const mslam::PointCloud>> map_{
      std::make_shared<const mslam::PointCloud>(cloud(0.0F, 2)),
      std::make_shared<const mslam::PointCloud>(cloud(3.0F, 4))};
};

TEST_F(RunFolderTest, TheFolderHoldsTheRun) {
  const mslam::RunData run = runData();
  fs::path folder;
  {
    mslam::RunWriter writer(dir_ / "parent" / "run");
    const mslam::RunCounts counts = writer.save(run);
    EXPECT_EQ(counts.poses, 2U);
    EXPECT_EQ(counts.map_points, 6U);
    EXPECT_EQ(counts.keyframes, 2U);
    EXPECT_EQ(counts.odometry_edges, 1U);
    EXPECT_EQ(counts.loop_closures, 1U);
    EXPECT_EQ(counts.images, 1U);
    folder = writer.folder();
  }

  EXPECT_EQ(readFile(folder / "config.jsonc"), run.config_text);
  std::ostringstream tum;
  mslam::writeTumTrajectory(tum, run.tum, run.trajectory);
  EXPECT_EQ(readFile(folder / "trajectory.tum"), tum.str());
  // map.ply has a normal per point (zero: these have too few neighbours),
  // a keyframe cloud has none.
  std::ostringstream map;
  const std::vector<Eigen::Vector3f> zeros(6, Eigen::Vector3f::Zero());
  auto comments = run.map_comments;
  comments.push_back(mslam::provenanceLine(
      "normals.hash", mslam::mapNormalsHash(run.map, zeros)));
  mslam::writePlyPointCloud(map, run.map, comments, zeros);
  EXPECT_EQ(readFile(folder / "map.ply"), map.str());
  EXPECT_NE(map.str().find("property float nx"), std::string::npos);
  EXPECT_EQ(
      readFile(folder / "keyframes" / "0000.ply").find("property float n"),
      std::string::npos);

  EXPECT_EQ(readFile(folder / "keyframes.csv"),
            "id,timestamp_ns,x,y,z,qx,qy,qz,qw,image,image_timestamp_ns\n"
            "0,1764000000123456789,1.000000000,-2.000000000,0.500000000,"
            "0.000000000,0.000000000,0.000000000,1.000000000,,\n"
            "1,1764000000223456789,2.000000000,-2.000000000,0.500000000,"
            "0.000000000,0.000000000,0.000000000,1.000000000,"
            "images/0001.jpg,1764000000200000001\n");
  EXPECT_EQ(readFile(folder / "edges.csv"),
            "from,to,kind,x,y,z,qx,qy,qz,qw,rms,matched_fraction\n"
            "0,1,odometry,1.000000000,-2.000000000,0.500000000,0.000000000,"
            "0.000000000,0.000000000,1.000000000,,\n"
            "0,1,loop,1.000000000,-2.000000000,0.500000000,0.000000000,"
            "0.000000000,0.000000000,1.000000000,0.012500,0.875000\n");
  EXPECT_EQ(readFile(folder / "images" / "0001.jpg"),
            std::string("\xff\xd8\x00\xff\xd9", 5));
  EXPECT_FALSE(fs::exists(folder / "images" / "0000.jpg"));

  const auto first =
      mslam::readPlyPointCloudWithComments(folder / "keyframes" / "0000.ply");
  EXPECT_EQ(first.cloud.size(), 3U);
  EXPECT_EQ(first.comments,
            (std::vector<std::string>{"mslam format_version = 1",
                                      "mslam frame = keyframe",
                                      "mslam keyframe = 0"}));
  EXPECT_TRUE(
      mslam::readPlyPointCloud(folder / "keyframes" / "0001.ply").empty());

  const mslam::RunInfo info = mslam::openRun(folder);
  EXPECT_EQ(info.commit, run.info.commit);
  EXPECT_EQ(info.config_path, run.info.config_path);
  EXPECT_EQ(info.overrides, run.info.overrides);
  EXPECT_FALSE(info.source.live);
  EXPECT_EQ(info.source.name, "rec.pbscan");
  EXPECT_EQ(info.source.hash, "00000000000000ab");
  EXPECT_EQ(info.strategy, mslam::SlamStrategy::PoseGraph);
  EXPECT_TRUE(info.map_frame);
  ASSERT_EQ(info.modes.size(), 2U);
  EXPECT_EQ(info.modes[0].mode, mslam::SlamMode::Mapping);
  EXPECT_EQ(info.modes[0].start_ns, 1'764'000'000'123'456'789);
  EXPECT_EQ(info.modes[1].mode, mslam::SlamMode::Localization);
  EXPECT_FALSE(info.modes[1].start_ns);
  ASSERT_TRUE(info.loaded_map);
  EXPECT_EQ(info.loaded_map->path, "runs/a/map.ply");
  EXPECT_EQ(info.loaded_map->hash, "0123456789abcdef");
  EXPECT_EQ(info.counts.poses, 2U);
  EXPECT_EQ(info.counts.map_points, 6U);
  EXPECT_EQ(info.counts.keyframes, 2U);
  EXPECT_EQ(info.counts.odometry_edges, 1U);
  EXPECT_EQ(info.counts.loop_closures, 1U);
  EXPECT_EQ(info.counts.images, 1U);
  EXPECT_EQ(readFile(folder / "run.json").back(), '\n');
}

TEST_F(RunFolderTest, ARunWithoutMapOrKeyframesHasThreeFiles) {
  mslam::RunData run = runData();
  run.has_map = false;
  run.graph = {};
  run.info.loaded_map.reset();
  run.info.source = {.live = true, .name = "10.0.0.2:50051", .hash = {}};
  const fs::path folder = save(run);
  std::size_t files = 0;
  for ([[maybe_unused]] const auto &entry : fs::directory_iterator(folder)) {
    ++files;
  }
  EXPECT_EQ(files, 3U); // config.jsonc, trajectory.tum, run.json
  const mslam::RunInfo info = mslam::openRun(folder);
  EXPECT_TRUE(info.source.live);
  EXPECT_EQ(info.source.name, "10.0.0.2:50051");
  EXPECT_FALSE(info.loaded_map);
  EXPECT_EQ(info.counts.map_points, 0U);
}

// A name without a parent folder, relative to the working directory.
TEST_F(RunFolderTest, ABareRelativeNameIsCreatedThere) {
  const fs::path before = fs::current_path();
  fs::current_path(dir_);
  const std::string first = errorOf([&] {
    mslam::RunWriter writer("garden");
    writer.save(runData());
  });
  const std::string again = errorOf([] { mslam::RunWriter writer("garden"); });
  fs::current_path(before);
  EXPECT_EQ(first, "(no error)");
  EXPECT_NE(again.find("garden already exists"), std::string::npos) << again;
  EXPECT_TRUE(fs::exists(dir_ / "garden" / "run.json"));
}

TEST_F(RunFolderTest, AnExistingFolderOrFileIsRefused) {
  fs::create_directories(dir_ / "full");
  writeFile(dir_ / "full" / "keep", "x");
  fs::create_directories(dir_ / "empty");
  writeFile(dir_ / "file", "x");
  for (const char *name : {"full", "empty", "file"}) {
    EXPECT_NE(errorOf([&] {
                mslam::RunWriter writer(dir_ / name);
              }).find("already exists"),
              std::string::npos)
        << name;
  }
  EXPECT_NE(errorOf([&] {
              mslam::RunWriter writer(dir_ / "empty/");
            }).find("it is an empty folder"),
            std::string::npos);
  EXPECT_TRUE(fs::exists(dir_ / "full" / "keep"));
  EXPECT_TRUE(fs::exists(dir_ / "empty"));
}

TEST_F(RunFolderTest, ATrailingSlashIsDropped) {
  mslam::RunWriter writer((dir_ / "run").string() + "/");
  EXPECT_EQ(writer.folder(), dir_ / "run");
  EXPECT_TRUE(fs::is_directory(dir_ / "run"));
}

TEST_F(RunFolderTest, ARunWithoutARowSavesNothingAndLeavesNoFolder) {
  mslam::RunData run = runData();
  run.trajectory.clear();
  {
    mslam::RunWriter writer(dir_ / "run");
    EXPECT_THROW(writer.save(run), std::runtime_error);
    EXPECT_TRUE(fs::is_empty(dir_ / "run"));
  }
  EXPECT_FALSE(fs::exists(dir_ / "run"));
}

// /dev/full opens and fails when written to, as a full disk does.
TEST_F(RunFolderTest, AFailedWriteNamesTheFileAndLeavesNoRunJson) {
  if (!fs::exists("/dev/full")) {
    GTEST_SKIP() << "no /dev/full";
  }
  int run = 0;
  for (const char *name :
       {"config.jsonc", "trajectory.tum", "map.ply", "keyframes/0000.ply",
        "images/0001.jpg", "keyframes.csv", "edges.csv"}) {
    SCOPED_TRACE(name);
    const fs::path folder = dir_ / ("run" + std::to_string(run++));
    mslam::RunWriter writer(folder);
    fs::create_directories((folder / name).parent_path());
    fs::create_symlink("/dev/full", folder / name);
    const std::string error = errorOf([&] { writer.save(runData()); });
    EXPECT_NE(error.find((folder / name).string()), std::string::npos) << error;
    EXPECT_FALSE(fs::exists(folder / "run.json"));
    EXPECT_THROW(mslam::openRun(folder), std::runtime_error);
  }
}

TEST_F(RunFolderTest, AFileOfASavedRunIsNotOverwritten) {
  const fs::path folder = save(runData());
  fs::create_symlink(folder / "map.ply", dir_ / "link.ply");
  for (const fs::path &file :
       {folder / "map.ply", folder / "run.json", folder / "trajectory.tum",
        folder / "keyframes" / "0000.ply", folder / "images" / "0001.jpg",
        folder / "keyframes" / ".." / "map.ply", dir_ / "link.ply"}) {
    const std::string error =
        errorOf([&file] { mslam::refuseToOverwriteRunFile(file); });
    EXPECT_NE(error.find("is a file of the saved run"), std::string::npos)
        << file << ": " << error;
  }
  // By a name relative to the run folder too.
  const fs::path before = fs::current_path();
  fs::current_path(folder);
  const std::string relative =
      errorOf([] { mslam::refuseToOverwriteRunFile("map.ply"); });
  fs::current_path(before);
  EXPECT_NE(relative, "(no error)");

  // A new file in a run folder, and files elsewhere, are allowed.
  writeFile(dir_ / "elsewhere.ply", "x");
  fs::create_directories(dir_ / "images");
  writeFile(dir_ / "images" / "a.jpg", "x");
  for (const fs::path &file :
       {folder / "dense.ply", folder / "keyframes" / "new.ply",
        dir_ / "elsewhere.ply", dir_ / "images" / "a.jpg", dir_ / "none"}) {
    EXPECT_NO_THROW(mslam::refuseToOverwriteRunFile(file)) << file;
  }
}

TEST_F(RunFolderTest, ADeletedMapIsReportedAsMissing) {
  const fs::path folder = save(runData());
  fs::remove(folder / "map.ply");
  const std::string error =
      errorOf([&folder] { mslam::resolveMapFile(folder); });
  EXPECT_NE(error.find("map.ply of the run"), std::string::npos) << error;
  EXPECT_NE(error.find("is missing"), std::string::npos) << error;
}

TEST_F(RunFolderTest, ReadersRefuseWhatIsNotACompleteRun) {
  const fs::path folder = save(runData());
  const std::string json = readFile(folder / "run.json");
  const auto expectRefused = [&folder](const char *what) {
    const std::string error = errorOf([&folder] { mslam::openRun(folder); });
    EXPECT_NE(error.find(what), std::string::npos) << error;
    EXPECT_THROW(mslam::resolveMapFile(folder), std::runtime_error);
  };

  fs::remove(folder / "run.json");
  expectRefused("is not a complete run: it has no run.json");
  writeFile(folder / "run.json", json.substr(0, json.size() / 2));
  expectRefused("run.json");

  std::string other = json;
  const auto version = other.find("\"format_version\" : 3");
  ASSERT_NE(version, std::string::npos) << other;
  other.replace(version, 20, "\"format_version\" : 4");
  writeFile(folder / "run.json", other);
  expectRefused("format version 4, this build reads 1 to 3");

  // Runs of the earlier formats are still read.
  for (const char *earlier :
       {"\"format_version\" : 1", "\"format_version\" : 2"}) {
    other.replace(version, 20, earlier);
    writeFile(folder / "run.json", other);
    EXPECT_NO_THROW(mslam::openRun(folder)) << earlier;
  }

  other = json;
  const auto key = other.find("\"strategy\"");
  ASSERT_NE(key, std::string::npos);
  other.replace(key, 10, "\"strategi\"");
  writeFile(folder / "run.json", other);
  expectRefused("strategy");
}

TEST_F(RunFolderTest, AMapPathIsAPlyOrARunWithAMap) {
  EXPECT_EQ(mslam::resolveMapFile("maps/house.ply"), "maps/house.ply");
  const fs::path folder = save(runData());
  EXPECT_EQ(mslam::resolveMapFile(folder), folder / "map.ply");
  EXPECT_EQ(mslam::resolveMapFile(folder.string() + "/"), folder / "map.ply");

  mslam::RunData localized = runData();
  localized.has_map = false;
  const std::string error =
      errorOf([&] { mslam::resolveMapFile(save(localized, "localized")); });
  EXPECT_NE(error.find("has no map of its own; it localized in "
                       "runs/a/map.ply"),
            std::string::npos)
      << error;
}

TEST_F(RunFolderTest, OnlyTheRunsRecordingPasses) {
  const fs::path recording = dir_ / "rec.pbscan";
  writeFile(recording, "scans");
  mslam::RunInfo info;
  info.source = {.live = false,
                 .name = recording.string(),
                 .hash = mslam::fnv1a64HexOfFile(recording)};
  EXPECT_TRUE(mslam::checkRecording(info, recording));
  writeFile(recording, "other scans");
  EXPECT_THROW(mslam::checkRecording(info, recording), std::runtime_error);
  info.source = {.live = true, .name = "host:1", .hash = {}};
  EXPECT_FALSE(mslam::checkRecording(info, recording));
}

// The reason of a write that fails, as on a full disk: /dev/full takes no byte.
// One file of each writer: bytes, trajectory and PLY.
TEST_F(RunFolderTest, AFailedWriteSaysWhy) {
  for (const char *file : {"config.jsonc", "trajectory.tum", "map.ply"}) {
    SCOPED_TRACE(file);
    mslam::RunWriter writer(dir_ / file);
    fs::create_symlink("/dev/full", writer.folder() / file);
    EXPECT_EQ(errorOf([&] { writer.save(runData()); }),
              "writing " + (writer.folder() / file).string() +
                  " failed: No space left on device");
  }
}

// dense_cloud: the recording of a run folder.
TEST_F(RunFolderTest, TheRecordingGivenElseTheFoldersOwn) {
  mslam::RunData run = runData();
  run.info.overrides.clear();
  run.info.loaded_map.reset();
  run.config_text =
      readFile(std::string(MSLAM_SOURCE_DIR) + "/test/integration/mslam.jsonc");
  run.info.source = {.live = true, .name = "host:1", .hash = {}};
  const fs::path folder = save(run);
  const fs::path given = dir_ / "given.pbscan";
  writeFile(given, "scans");
  const auto load = [&](std::optional<std::string> recording) {
    mslam::DenseCloudArguments arguments;
    arguments.run_folder = folder.string();
    arguments.recording_path = std::move(recording);
    mslam::loadDenseCloudInputs(arguments);
    return *arguments.recording_path;
  };

  EXPECT_EQ(errorOf([&] { load(std::nullopt); }),
            "the run's raw data was not stored: give its recording after the "
            "run folder");
  EXPECT_EQ(load(given.string()), given.string());

  const fs::path own = folder / mslam::kRunRecordingFile;
  writeFile(own, "raw");
  EXPECT_EQ(load(std::nullopt), own.string());
  EXPECT_EQ(load(given.string()), given.string());
}

TEST(BenchOptions, SwitchesAreModesAtIncreasingScans) {
  const auto switches = mslam::bench::parseSwitches("4=localization,9=mapping");
  ASSERT_TRUE(switches);
  ASSERT_EQ(switches->size(), 2U);
  EXPECT_EQ((*switches)[0].scan, 4U);
  EXPECT_EQ((*switches)[0].mode, mslam::SlamMode::Localization);
  EXPECT_EQ((*switches)[1].scan, 9U);
  EXPECT_EQ((*switches)[1].mode, mslam::SlamMode::Mapping);
  for (const char *bad :
       {"4=flying", "", "5", "5=", "0=mapping", "x=mapping",
        "5=mapping,5=localization", "6=mapping,5=localization"}) {
    EXPECT_FALSE(mslam::bench::parseSwitches(bad)) << bad;
  }
}

TEST(BuildInfo, IsACommitOrUnknown) {
  const std::string commit(mslam::buildCommit());
  EXPECT_TRUE(
      std::regex_match(commit, std::regex("unknown|[0-9a-f]{40}(-dirty)?")))
      << commit;
}

// --- Camera frames -----------------------------------------------------------

TEST(CameraClockWarning, OnlyForFramesOutsideTheRun) {
  EXPECT_FALSE(mslam::cameraClockWarning({}));
  EXPECT_FALSE(mslam::cameraClockWarning({.frames = 4, .inside = 3}));
  const auto some =
      mslam::cameraClockWarning({.frames = 9, .inside = 5, .outside = 2});
  ASSERT_TRUE(some);
  EXPECT_NE(some->find("2 of 9 camera frames"), std::string::npos) << *some;
  EXPECT_EQ(some->find("another clock"), std::string::npos) << *some;
  const auto all =
      mslam::cameraClockWarning({.frames = 9, .inside = 0, .outside = 9});
  ASSERT_TRUE(all);
  EXPECT_NE(all->find("another clock"), std::string::npos) << *all;
}

// The replay hands the recording's frames to the pipeline only when asked to.
TEST_F(RunFolderTest, TheReplayPushesTheRecordingsFramesOnRequest) {
  const fs::path recording = dir_ / "frames.pbscan";
  {
    msensor::ScanRecorder recorder(std::make_shared<msensor::File>());
    recorder.start(recording.string());
    for (int i = 0; i < 3; ++i) {
      mslam::Scan scan;
      scan.header.timestamp = 1'000'000'000ULL + i * 100'000'000ULL;
      scan.points = cloud(2.0F, 100);
      sensors::CameraStreamReply frame;
      frame.mutable_header()->set_timestamp(scan.header.timestamp);
      frame.set_encoding(sensors::MJPEG);
      frame.set_image_data("jpeg");
      recorder.record(frame);
      recorder.record(scan);
    }
  }
  mslam::SlamConfiguration config;
  config.with_imu = false;
  for (const bool with_frames : {false, true}) {
    const auto map = mslam::replay::makeMappingMap(config);
    mslam::Slam slam(spdlog::default_logger(), config, map);
    mslam::replay::SilentOutput output;
    mslam::SlamPipeline pipeline(slam, config, spdlog::default_logger(),
                                 output);
    mslam::replay::replayThroughPipeline(
        pipeline, recording,
        [&pipeline](const mslam::Scan &scan) {
          pipeline.processSyncedScan(scan);
          return true;
        },
        with_frames);
    const auto counts = pipeline.keyframeImages().counts();
    EXPECT_EQ(counts.frames, with_frames ? 3U : 0U);
    EXPECT_EQ(counts.inside, with_frames ? 3U : 0U);
  }
}

// --- The configuration of a run ----------------------------------------------

constexpr const char *kConfig = R"({
  // A relative map: relative to this file's directory.
  "imu": true, "lidar": true, "imu_acceleration_scale": 9.80665,
  "log_level": "info", "map_type": "voxel", "remote_scanner": "local",
  "preprocessor": {"voxel_size": 0.1, "min_distance_to_center": 1.0,
    "min_intensity": 0, "downsample_filter": "voxel_hash", "deskew": true,
    "points_per_second": 200000},
  "map": {"resolution": 0.1, "max_points_per_voxel": 5},
  "slam": {"optimizer_iterations": 3, "reg_iterations": 3,
    "max_correspondence_distance": 0.3},
  "localization": {"map": "maps/a.ply"}
})";

using RunConfiguration = RunFolderTest;

TEST_F(RunConfiguration, TheOverridesGiveTheRunsConfigurationAgain) {
  fs::create_directories(dir_ / "cfg");
  const std::string path = (dir_ / "cfg" / "run.jsonc").string();
  writeFile(path, kConfig);
  const std::vector<std::vector<const char *>> command_lines = {
      {},
      {"--imu-fusion", "dead_reckoning"},
      {"--metric", "point_to_point"},
      {"--threads", "4"},
      {"--deskew-translation", "off"},
      {"--strategy", "pose_graph"},
      {"--mode", "localization"},
      {"--mode", "mapping"},
      {"--map", "other/b.ply"},
      {"--mode", "localization", "--map", "b.ply", "--initial-pose",
       "0.1,-2,3.000000001,0.7", "--threads", "0"}};
  for (const auto &options : command_lines) {
    std::vector<const char *> argv = {"bench_slam", path.c_str(), "r.pbscan"};
    argv.insert(argv.end(), options.begin(), options.end());
    const auto parsed = mslam::bench::parseOptions(
        static_cast<int>(argv.size()), const_cast<char **>(argv.data()));
    ASSERT_TRUE(parsed);
    const auto [config, source] = mslam::bench::configure(*parsed);
    SCOPED_TRACE(options.empty() ? "no option" : options.front());
    EXPECT_EQ(source.text, kConfig);
    EXPECT_EQ(source.overrides.empty(), options.empty());
    EXPECT_NO_THROW(mslam::checkConfigSource(config, source));
    EXPECT_TRUE(mslam::parseConfig(source.text, dir_ / "cfg",
                                   source.overrides) == config);
  }
}

TEST_F(RunConfiguration, TheRunsConfigurationHasItsOverrides) {
  mslam::RunData run;
  run.info.config_path = "cfg/run.jsonc";
  run.info.overrides = {
      {"preprocessor.deskew_translation", false, "command line"}};
  run.config_text = kConfig;
  run.trajectory = {{1, Eigen::Affine3d::Identity()}};
  mslam::RunWriter writer(dir_ / "run");
  writer.save(run);
  ASSERT_TRUE(
      mslam::parseConfig(kConfig, "cfg").preprocessor.deskew_translation);
  const auto info = mslam::openRun(writer.folder());
  EXPECT_FALSE(mslam::loadRunConfiguration(writer.folder(), info)
                   .preprocessor.deskew_translation);
}

TEST_F(RunConfiguration, ARepeatCountBelowOneIsRefused) {
  for (const char *repeats : {"0", "-1", "x", "2x"}) {
    std::vector<const char *> argv = {"bench_slam", "c.jsonc", "r.pbscan",
                                      repeats};
    EXPECT_FALSE(mslam::bench::parseOptions(static_cast<int>(argv.size()),
                                            const_cast<char **>(argv.data())))
        << repeats;
  }
}

TEST_F(RunConfiguration, ASettingChangedWithoutBeingRecordedIsRefused) {
  const std::string path = (dir_ / "run.jsonc").string();
  writeFile(path, kConfig);
  auto config = mslam::loadConfig(path);
  const mslam::ConfigSource source{
      .path = path, .text = kConfig, .overrides = {}};
  EXPECT_NO_THROW(mslam::checkConfigSource(config, source));
  config.map_parameters.resolution = 0.2F;
  EXPECT_THROW(mslam::checkConfigSource(config, source), std::runtime_error);
}

TEST_F(RunConfiguration, OnlyTheFilesMapIsRelativeToItsDirectory) {
  const auto from_file = mslam::parseConfig(kConfig, "cfg");
  EXPECT_EQ(from_file.localization.map, "cfg/maps/a.ply");
  const std::vector<mslam::ConfigOverride> overrides = {
      {"localization.map", "maps/a.ply", "command line"}};
  EXPECT_EQ(mslam::parseConfig(kConfig, "cfg", overrides).localization.map,
            "maps/a.ply");

  // A run's configuration resolves as the original did, not from the folder.
  mslam::RunData run;
  run.info.config_path = "cfg/run.jsonc";
  run.config_text = kConfig;
  run.trajectory = {{1, Eigen::Affine3d::Identity()}};
  mslam::RunWriter writer(dir_ / "run");
  writer.save(run);
  const auto info = mslam::openRun(writer.folder());
  EXPECT_EQ(mslam::loadRunConfiguration(writer.folder(), info).localization.map,
            "cfg/maps/a.ply");
}

} // namespace
