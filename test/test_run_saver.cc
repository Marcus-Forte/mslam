// RunSaver: a run saved while it goes on, one save at a time, written on a
// thread of its own.

#include "GateSink.hh"
#include "RunSession.hh"

#include "mslam/slam/Slam.hh"
#include "mslam/slam/run/RequestedSaves.hh"
#include "mslam/slam/run/RunFolder.hh"
#include "mslam/slam/run/RunSaver.hh"

#include <gtest/gtest.h>
#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>

#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <memory>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <thread>

namespace {

namespace fs = std::filesystem;

using test::k_recording;
using test::k_source;
using test::Session;
using test::silentLogger;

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

TEST_F(RunSaverTest, TheStatusFollowsTheLastSave) {
  const auto sink = std::make_shared<test::GateSink>();
  Session run;
  mslam::RunSaver saver(run.settings, k_source, k_recording,
                        test::gatedLogger(sink));
  EXPECT_EQ(saver.status().state, mslam::SaveState::None);

  // No scan has a pose: the save fails.
  ASSERT_TRUE(saver.request(writer("empty")));
  EXPECT_TRUE(saver.poll(run.pipeline));
  saver.wait();
  EXPECT_EQ(saver.status().state, mslam::SaveState::Failed);
  EXPECT_EQ(saver.status().folder, "empty");
  EXPECT_NE(saver.status().error.find("no scan has a pose"), std::string::npos);

  run.feed(3);
  ASSERT_TRUE(saver.request(writer("run")));
  EXPECT_EQ(saver.status().state, mslam::SaveState::Saving); // wanted
  EXPECT_EQ(saver.status().folder, "run");
  EXPECT_EQ(saver.status().error, "");
  {
    const std::lock_guard hold(sink->gate);
    EXPECT_TRUE(saver.poll(run.pipeline));
    EXPECT_EQ(saver.status().state, mslam::SaveState::Saving); // being written
  }
  saver.wait();
  EXPECT_EQ(saver.status().state, mslam::SaveState::Saved);
  EXPECT_EQ(saver.status().folder, "run");
}

class RequestedSavesTest : public RunSaverTest {
protected:
  /// Saves that take requests.
  std::unique_ptr<mslam::RequestedSaves>
  openSaves(const Session &run, const fs::path &runs_folder) const {
    auto requested = saves(run, runs_folder);
    requested->open();
    return requested;
  }
  std::unique_ptr<mslam::RequestedSaves>
  saves(const Session &run, const fs::path &runs_folder) const {
    mslam::SlamConfiguration settings = run.settings;
    settings.runs_folder = runs_folder.string();
    return std::make_unique<mslam::RequestedSaves>(settings, k_source,
                                                   k_recording, silentLogger());
  }
  std::size_t folders() const {
    return static_cast<std::size_t>(
        std::distance(fs::directory_iterator(dir_ / "runs"), {}));
  }
};

TEST_F(RequestedSavesTest, EachSaveGetsAFolderNamedAfterTheTime) {
  Session run;
  run.feed(3);
  const auto requested = openSaves(run, dir_ / "runs" / ""); // not there yet
  EXPECT_TRUE(fs::is_directory(dir_ / "runs"));
  EXPECT_EQ(folders(), 0U);

  // Several within a second or two: the names differ all the same.
  std::set<std::string> names;
  for (int i = 0; i < 4; ++i) {
    const std::string name = requested->requestSave();
    EXPECT_TRUE(std::regex_match(
        name, std::regex(R"(\d{4}-\d\d-\d\d_\d\d-\d\d-\d\d(_\d+)?)")))
        << name;
    EXPECT_TRUE(names.insert(name).second) << name;
    EXPECT_TRUE(requested->saver().poll(run.pipeline));
    requested->saver().wait();
    EXPECT_EQ(requested->saveStatus().state, mslam::SaveState::Saved);
    EXPECT_EQ(mslam::openRun(dir_ / "runs" / name).counts.poses, 3U);
  }
  EXPECT_EQ(folders(), 4U);
}

TEST_F(RequestedSavesTest, ATakenNameGetsASuffix) {
  Session run;
  const auto requested = openSaves(run, dir_ / "runs");
  // Every name a request of the next seconds would take.
  const std::time_t now = std::time(nullptr);
  for (std::time_t second = now; second < now + 30; ++second) {
    std::tm local{};
    localtime_r(&second, &local);
    char name[sizeof "2026-12-25_16-43-55"] = {};
    std::strftime(name, sizeof name, "%Y-%m-%d_%H-%M-%S", &local);
    fs::create_directory(dir_ / "runs" / name);
  }
  const std::string name = requested->requestSave();
  ASSERT_TRUE(name.ends_with("_2")) << name;
  EXPECT_TRUE(fs::exists(dir_ / "runs" / name.substr(0, name.size() - 2)));
}

TEST_F(RequestedSavesTest, RefusedWhileASaveIsUnderWay) {
  Session run;
  const auto requested = openSaves(run, dir_ / "runs");
  const std::string name = requested->requestSave();
  try {
    requested->requestSave();
    FAIL() << "not refused";
  } catch (const std::runtime_error &error) {
    EXPECT_EQ(error.what(), "another save is under way: " + name);
  }
  EXPECT_EQ(folders(), 1U);
}

TEST_F(RequestedSavesTest, TakesRequestsOnlyBetweenOpenAndClose) {
  Session run;
  run.feed(3);
  const auto requested = saves(run, dir_ / "runs");
  const auto expectRefused = [&] {
    try {
      requested->requestSave();
      FAIL() << "not refused";
    } catch (const std::runtime_error &error) {
      EXPECT_STREQ(error.what(), "mslam is starting or ending");
    }
  };
  expectRefused();
  EXPECT_EQ(folders(), 0U);
  EXPECT_EQ(requested->saveStatus().state, mslam::SaveState::None);

  requested->open();
  const std::string name = requested->requestSave();
  requested->close();
  expectRefused();
  // The save accepted before goes on.
  EXPECT_EQ(requested->saveStatus().state, mslam::SaveState::Saving);
  EXPECT_TRUE(requested->saver().poll(run.pipeline));
  requested->saver().wait();
  EXPECT_EQ(requested->saveStatus().state, mslam::SaveState::Saved);
  EXPECT_EQ(requested->saveStatus().folder, name);
  expectRefused();
  EXPECT_EQ(folders(), 1U);
}

TEST_F(RequestedSavesTest, AFolderThatCannotBeMadeSaysWhy) {
  Session run;
  std::ofstream(dir_ / "file") << "in the way";
  EXPECT_THROW(saves(run, dir_ / "file"), std::runtime_error);

  const auto requested = openSaves(run, dir_ / "runs");
  fs::remove_all(dir_ / "runs");
  std::ofstream(dir_ / "runs") << "in the way";
  try {
    requested->requestSave();
    FAIL() << "not refused";
  } catch (const std::runtime_error &error) {
    EXPECT_NE(std::string(error.what()).find("cannot create"),
              std::string::npos)
        << error.what();
  }
  EXPECT_EQ(requested->saveStatus().state, mslam::SaveState::None);
}

} // namespace
