// SensorRecording: the raw data of a run, written as it arrives.

#include "mslam/slam/live/SensorRecording.hh"

#include "msensor/conversions/camera_conversions.hh"
#include "msensor/conversions/lidar_imu_conversions.hh"
#include "msensor/recorder/scan_player.hh"

#include <gtest/gtest.h>
#include <spdlog/logger.h>
#include <spdlog/sinks/ostream_sink.h>

#include <array>
#include <csignal>
#include <fcntl.h>
#include <filesystem>
#include <memory>
#include <sstream>
#include <string>
#include <sys/resource.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

namespace fs = std::filesystem;

std::shared_ptr<spdlog::logger> silentLogger() {
  return std::make_shared<spdlog::logger>("silent");
}

std::shared_ptr<const mslam::Scan> scan(std::uint64_t stamp,
                                        std::size_t points = 100) {
  auto out = std::make_shared<mslam::Scan>();
  out->header.timestamp = stamp;
  for (std::size_t i = 0; i < points; ++i) {
    out->points.emplace_back(static_cast<float>(i), 1.0F, 2.0F, 3.0F);
  }
  return out;
}

msensor::IMUData imu(std::uint64_t stamp) {
  msensor::IMUData out{};
  out.az = 1.0F;
  out.header.timestamp = stamp;
  return out;
}

std::shared_ptr<const msensor::CameraFrame> frame(std::uint64_t stamp) {
  auto out = std::make_shared<msensor::CameraFrame>();
  out->header.timestamp = stamp;
  out->jpeg = {1, 2, 3};
  return out;
}

// The entries of a recording; next() throws on a truncated one.
std::vector<std::string> entries(const fs::path &path) {
  msensor::ScanPlayer player{path};
  std::vector<std::string> out;
  while (player.next()) {
    out.push_back(player.getLastEntry().SerializeAsString());
  }
  return out;
}

class SensorRecordingTest : public ::testing::Test {
protected:
  void SetUp() override {
    dir_ = fs::temp_directory_path() /
           ("mslam_recording_" + std::to_string(::getpid()) + "_" +
            ::testing::UnitTest::GetInstance()->current_test_info()->name());
    fs::remove_all(dir_);
    fs::create_directories(dir_);
    file_ = dir_ / "recording.pbscan";
  }
  void TearDown() override { fs::remove_all(dir_); }

  fs::path dir_;
  fs::path file_;
};

TEST_F(SensorRecordingTest, HoldsEverySampleInTheOrderGiven) {
  mslam::SensorRecording recording(file_, silentLogger());
  recording.record(scan(10));
  recording.record(imu(11));
  recording.record(frame(12));
  recording.record(scan(20));
  EXPECT_EQ(recording.finish(), "");

  std::vector<std::string> expected(4);
  sensors::RecordingEntry entry;
  msensor::toProtobuf(*scan(10), *entry.mutable_scan());
  expected[0] = entry.SerializeAsString();
  msensor::toProtobuf(imu(11), *entry.mutable_imu());
  expected[1] = entry.SerializeAsString();
  msensor::toProtobuf(*frame(12), *entry.mutable_camera());
  expected[2] = entry.SerializeAsString();
  msensor::toProtobuf(*scan(20), *entry.mutable_scan());
  expected[3] = entry.SerializeAsString();
  EXPECT_EQ(entries(file_), expected);
}

TEST_F(SensorRecordingTest, AnEmptyRecordingLeavesNoFile) {
  {
    mslam::SensorRecording recording(file_, silentLogger());
    EXPECT_TRUE(fs::exists(file_));
    EXPECT_EQ(recording.finish(), "");
  }
  EXPECT_FALSE(fs::exists(file_));
  {
    const mslam::SensorRecording unfinished(file_, silentLogger());
  }
  EXPECT_FALSE(fs::exists(file_));
}

TEST_F(SensorRecordingTest, ThrowsIfTheFileCannotBeCreated) {
  EXPECT_THROW(
      mslam::SensorRecording(dir_ / "no" / "folder.pbscan", silentLogger()),
      std::runtime_error);
}

// A pipe that nothing reads holds the writer up, as a disk that hangs would.
TEST_F(SensorRecordingTest, RecordNeverWaitsAndTheLostSamplesAreCounted) {
  ASSERT_EQ(::mkfifo(file_.c_str(), 0600), 0);
  const int reader = ::open(file_.c_str(), O_RDONLY | O_NONBLOCK);
  ASSERT_GE(reader, 0);
  std::ostringstream log;
  const auto logger = std::make_shared<spdlog::logger>(
      "log", std::make_shared<spdlog::sinks::ostream_sink_mt>(log));
  mslam::SensorRecording recording(file_, logger, /*queue_depth=*/4);
  // Far more than the pipe holds; a record() that waited would hang here.
  for (int i = 0; i < 100; ++i) {
    recording.record(scan(static_cast<std::uint64_t>(i), 20'000));
  }

  ASSERT_EQ(::fcntl(reader, F_SETFL, 0), 0);
  std::thread drain([reader] {
    std::array<char, 4096> buffer{};
    while (::read(reader, buffer.data(), buffer.size()) > 0) {
    }
  });
  const std::string missing = recording.finish();
  drain.join();
  ::close(reader);
  EXPECT_NE(missing.find("samples of the raw data were lost"),
            std::string::npos)
      << missing;
  EXPECT_NE(log.str().find("[warning] " + missing), std::string::npos)
      << log.str();
}

// As a full disk: the write fails within an entry.
TEST_F(SensorRecordingTest, AfterAWriteErrorTheFileEndsAtAWholeEntry) {
  rlimit before{};
  ASSERT_EQ(::getrlimit(RLIMIT_FSIZE, &before), 0);
  const auto handler = std::signal(SIGXFSZ, SIG_IGN);
  const rlimit limit{.rlim_cur = 10'000, .rlim_max = before.rlim_max};
  ASSERT_EQ(::setrlimit(RLIMIT_FSIZE, &limit), 0);

  std::string missing;
  {
    mslam::SensorRecording recording(file_, silentLogger());
    for (int i = 0; i < 20; ++i) {
      recording.record(scan(static_cast<std::uint64_t>(i)));
    }
    missing = recording.finish();
  }
  ::setrlimit(RLIMIT_FSIZE, &before);
  std::signal(SIGXFSZ, handler);

  EXPECT_EQ(missing.rfind("the raw data ends early: ", 0), 0U) << missing;
  std::vector<std::string> read;
  EXPECT_NO_THROW(read = entries(file_));
  EXPECT_GT(read.size(), 0U);
  EXPECT_LT(read.size(), 20U);
}

} // namespace
