// RunSaver: a run saved while it goes on, one save at a time, written on a
// thread of its own.

#include "GateSink.hh"
#include "PipelineReplay.hh"
#include "SyntheticScene.hh"

#include "mslam/slam/Slam.hh"
#include "mslam/slam/run/RunFolder.hh"
#include "mslam/slam/run/RunSaver.hh"

#include <gtest/gtest.h>
#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <thread>

namespace {

namespace fs = std::filesystem;

std::shared_ptr<spdlog::logger> silentLogger() {
  auto logger = spdlog::default_logger();
  logger->set_level(spdlog::level::off);
  return logger;
}

mslam::SlamConfiguration config(bool pose_graph) {
  mslam::SlamConfiguration out;
  out.with_imu = false;
  out.map_parameters.resolution = 0.1F;
  out.preprocessor.voxel_size = 0.1F;
  out.parameters.max_correspondence_distance = 0.3F;
  if (pose_graph) {
    out.strategy = mslam::SlamStrategy::PoseGraph;
    out.pose_graph.synchronous = false;
    out.pose_graph.keyframe_max_interval_s = 0.3;
  }
  return out;
}

struct Session {
  explicit Session(bool pose_graph = false,
                   std::shared_ptr<spdlog::logger> logger = silentLogger())
      : settings(config(pose_graph)),
        slam(logger, settings, mslam::replay::makeMappingMap(settings)),
        pipeline(slam, settings, logger, output) {}

  void feed(int count) {
    for (int i = 0; i < count; ++i, ++scans) {
      mslam::Scan scan;
      scan.header.timestamp = 1'000'000'000ULL + scans * 100'000'000ULL;
      scan.points = test::sampleRoom(100.0F, 1);
      pipeline.processScan(scan, {});
    }
  }

  mslam::SlamConfiguration settings;
  mslam::Slam slam;
  mslam::replay::SilentOutput output;
  mslam::SlamPipeline pipeline;
  std::uint64_t scans = 0;
};

const mslam::ConfigSource k_source = {
    .path = "a.jsonc", .text = "{}\n", .overrides = {}};
const mslam::RunSource k_recording = {
    .live = false, .name = "rec.pbscan", .hash = "00000000000000ab"};

std::string readFile(const fs::path &path) {
  std::ifstream file(path, std::ios::binary);
  std::ostringstream text;
  text << file.rdbuf();
  return std::move(text).str();
}

class RunSaverTest : public ::testing::Test {
protected:
  void SetUp() override {
    dir_ =
        fs::temp_directory_path() /
        ("mslam_saver_" +
         std::string(
             ::testing::UnitTest::GetInstance()->current_test_info()->name()));
    fs::remove_all(dir_);
    fs::create_directories(dir_);
  }
  void TearDown() override { fs::remove_all(dir_); }

  std::unique_ptr<mslam::RunWriter> writer(const char *name) const {
    return std::make_unique<mslam::RunWriter>(dir_ / name);
  }

  fs::path dir_;
};

TEST_F(RunSaverTest, OneSaveAtATime) {
  const auto sink = std::make_shared<test::GateSink>();
  Session run;
  run.feed(12);
  mslam::RunSaver saver(run.settings, k_source, k_recording,
                        test::gatedLogger(sink));
  EXPECT_TRUE(saver.poll(run.pipeline)); // nothing wanted
  EXPECT_FALSE(saver.wait());

  ASSERT_TRUE(saver.request(writer("a")));
  EXPECT_FALSE(saver.request(writer("b"))); // wanted, not taken
  EXPECT_FALSE(fs::exists(dir_ / "b"));
  EXPECT_FALSE(saver.wait()); // does not wait for a save not taken
  {
    const std::lock_guard hold(sink->gate);
    EXPECT_TRUE(saver.poll(run.pipeline));
    EXPECT_FALSE(saver.request(writer("b"))); // being written
  }
  const auto outcome = saver.wait();
  ASSERT_TRUE(outcome);
  EXPECT_EQ(outcome->error, "");
  EXPECT_EQ(outcome->folder, dir_ / "a");
  EXPECT_EQ(outcome->counts.poses, 12U);
  EXPECT_GT(outcome->copy_ms, 0.0);

  ASSERT_TRUE(saver.request(writer("b")));
  run.feed(3);
  EXPECT_TRUE(saver.poll(run.pipeline));
  EXPECT_EQ(saver.wait()->counts.poses, 15U);
  EXPECT_EQ(mslam::openRun(dir_ / "b").counts.poses, 15U);
}

TEST_F(RunSaverTest, TheCopyOwnsOrSharesAllOfTheRun) {
  const auto sink = std::make_shared<test::GateSink>();
  for (const bool pose_graph : {false, true}) {
    SCOPED_TRACE(pose_graph);
    Session run(pose_graph);
    run.feed(25);
    // The back end has all it was given.
    while (!run.pipeline.snapshot()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    const std::string name = pose_graph ? "graph" : "odometry";
    const auto expected =
        mslam::collectRun(run.pipeline, run.settings, k_source, k_recording);
    writer((name + "_direct").c_str())->save(*expected);

    mslam::RunSaver saver(run.settings, k_source, k_recording,
                          test::gatedLogger(sink));
    ASSERT_TRUE(saver.request(writer(name.c_str())));
    {
      const std::lock_guard hold(sink->gate);
      ASSERT_TRUE(saver.poll(run.pipeline));
      run.pipeline.reset(); // before anything is written
      run.feed(3);
    }
    ASSERT_EQ(saver.wait()->error, "");
    std::size_t files = 0;
    for (const auto &entry :
         fs::recursive_directory_iterator(dir_ / (name + "_direct"))) {
      if (entry.is_regular_file()) {
        const auto file = fs::relative(entry.path(), dir_ / (name + "_direct"));
        EXPECT_TRUE(readFile(entry.path()) == readFile(dir_ / name / file))
            << file;
        ++files;
      }
    }
    EXPECT_GE(files, pose_graph ? 7U : 4U);
  }
}

TEST_F(RunSaverTest, AFailedSaveIsReportedAndTheNextOneWorks) {
  Session run;
  mslam::RunSaver saver(run.settings, k_source, k_recording, silentLogger());
  // No scan has a pose yet.
  ASSERT_TRUE(saver.request(writer("empty")));
  EXPECT_TRUE(saver.poll(run.pipeline));
  auto outcome = saver.wait();
  ASSERT_TRUE(outcome);
  EXPECT_NE(outcome->error.find("no scan has a pose"), std::string::npos)
      << outcome->error;
  EXPECT_FALSE(fs::exists(dir_ / "empty"));

  run.feed(3);
  auto blocked = writer("blocked");
  fs::create_directory(dir_ / "blocked" / "config.jsonc");
  ASSERT_TRUE(saver.request(std::move(blocked)));
  EXPECT_TRUE(saver.poll(run.pipeline));
  outcome = saver.wait();
  EXPECT_NE(outcome->error.find("config.jsonc"), std::string::npos)
      << outcome->error;
  EXPECT_FALSE(fs::exists(dir_ / "blocked" / "run.json"));

  ASSERT_TRUE(saver.request(writer("good")));
  EXPECT_TRUE(saver.poll(run.pipeline));
  EXPECT_EQ(saver.wait()->error, "");
  EXPECT_EQ(mslam::openRun(dir_ / "good").counts.poses, 3U);
}

TEST_F(RunSaverTest, ASaveWaitsWhileTheBackEndIsBehind) {
  const auto sink = std::make_shared<test::GateSink>();
  Session run(true, test::gatedLogger(sink));
  mslam::RunSaver saver(run.settings, k_source, k_recording, silentLogger());
  ASSERT_TRUE(saver.request(writer("run")));
  {
    const std::lock_guard hold(sink->gate);
    run.feed(12); // the origin keyframe waits for the worker
    EXPECT_FALSE(saver.poll(run.pipeline));
    EXPECT_FALSE(saver.wait());
  }
  while (!saver.poll(run.pipeline)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  EXPECT_EQ(saver.wait()->error, "");
}

TEST_F(RunSaverTest, ASaveNeverTakenIsWarnedOfAndLeavesNoFolder) {
  Session run;
  std::ostringstream log;
  {
    mslam::RunSaver saver(
        run.settings, k_source, k_recording,
        std::make_shared<spdlog::logger>(
            "saver", std::make_shared<spdlog::sinks::ostream_sink_mt>(log)));
    ASSERT_TRUE(saver.request(writer("run")));
    EXPECT_TRUE(fs::exists(dir_ / "run"));
  }
  EXPECT_FALSE(fs::exists(dir_ / "run"));
  EXPECT_NE(log.str().find("not saved to " + (dir_ / "run").string()),
            std::string::npos)
      << log.str();
}

TEST_F(RunSaverTest, TheDestructorWritesTheSaveTaken) {
  Session run;
  run.feed(12);
  {
    mslam::RunSaver saver(run.settings, k_source, k_recording, silentLogger());
    ASSERT_TRUE(saver.request(writer("run")));
    ASSERT_TRUE(saver.poll(run.pipeline));
  }
  EXPECT_EQ(mslam::openRun(dir_ / "run").counts.poses, 12U);
}

} // namespace
