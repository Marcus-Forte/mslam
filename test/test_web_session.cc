// The replay session that the browser drives (wasm/WebSession.hh): time-gated
// advance, step, flush at the end, and a corrupt chunk. Uses the integration
// configuration and a small synthetic recording (a wall in front of a static
// sensor), so the test is fast and needs no data files.

#include "WebSession.hh"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

constexpr std::uint64_t kStartNs =
    1791122987742198740ULL; // the recordings' clock magnitude

/// One record of the synthetic recording, in time order.
struct Event {
  double time_s;
  bool is_scan;
};

std::vector<Event> recordingEvents() {
  std::vector<Event> events;
  for (int i = 0; i <= 400; ++i) { // IMU at 200 Hz for two seconds
    events.push_back({i * 0.005, false});
  }
  for (int i = 1; i <= 15; ++i) { // scans at 10 Hz, the last one at 1.5 s
    events.push_back({i * 0.1, true});
  }
  std::stable_sort(
      events.begin(), events.end(),
      [](const Event &a, const Event &b) { return a.time_s < b.time_s; });
  return events;
}

std::vector<std::uint8_t> chunkOf(const std::vector<Event> &events) {
  std::vector<std::uint8_t> bytes;
  mslam::chunk::appendChunkHeader(bytes);
  mslam::chunk::QuantStats stats;
  for (const auto &event : events) {
    const auto timestamp =
        kStartNs + static_cast<std::uint64_t>(std::llround(event.time_s * 1e9));
    if (event.is_scan) {
      msensor::Scan3DI scan;
      scan.header = {timestamp, 0};
      for (int k = 0; k < 400; ++k) {
        const double angle = 0.02 * k;
        scan.points.push_back({5.0F, static_cast<float>(4.0 * std::sin(angle)),
                               static_cast<float>(2.0 * std::cos(angle)),
                               100.0F});
      }
      mslam::chunk::appendQuantizedScan(
          bytes, scan, mslam::chunk::kDefaultPointUnitUm, stats);
    } else {
      msensor::IMUData imu{};
      imu.header = {timestamp, 0};
      imu.az = 1.0F; // specific force in g, the recordings' convention
      mslam::chunk::appendImu(bytes, imu);
    }
  }
  return bytes;
}

std::string configPath() {
  return std::string(MSLAM_SOURCE_DIR) + "/test/integration/mslam.jsonc";
}

std::size_t scanCount(const std::vector<Event> &events) {
  std::size_t count = 0;
  for (const auto &event : events) {
    count += event.is_scan ? 1U : 0U;
  }
  return count;
}

} // namespace

TEST(WebSession, AdvanceIsGatedByTimeAndFlushesAtTheEnd) {
  const auto events = recordingEvents();
  // Two chunks, split at 0.75 s: the session must not need the second one for
  // the first part.
  std::vector<Event> first;
  std::vector<Event> second;
  for (const auto &event : events) {
    (event.time_s < 0.75 ? first : second).push_back(event);
  }

  mslam::replay::WebSession session(configPath());
  EXPECT_EQ(session.advance(10.0, 0), 0U); // nothing queued
  session.pushChunk(chunkOf(first));

  const auto early = session.advance(0.5, 0);
  EXPECT_LT(early, scanCount(events));
  for (const auto &result : session.replayer().results()) {
    EXPECT_LE(session.secondsOf(result.timestamp_ns), 0.5 + 1e-9);
  }
  EXPECT_EQ(session.secondsOf(kStartNs), 0.0);

  session.pushChunk(chunkOf(second));
  EXPECT_FALSE(session.finished());
  session.endInput();
  session.advance(1e300, 0);
  EXPECT_TRUE(session.finished());
  EXPECT_EQ(session.replayer().scans(), scanCount(events));
}

TEST(WebSession, StepProcessesOneScanAtATime) {
  const auto events = recordingEvents();
  mslam::replay::WebSession session(configPath());
  session.pushChunk(chunkOf(events));
  EXPECT_EQ(session.advance(1e300, 1), 1U);
  EXPECT_EQ(session.advance(1e300, 1), 1U);
  EXPECT_EQ(session.replayer().scans(), 2U);
}

TEST(WebSession, CorruptChunkIsReportedNotSkipped) {
  auto bytes = chunkOf(recordingEvents());
  bytes.resize(bytes.size() - 100); // the last record is cut short
  mslam::replay::WebSession session(configPath());
  session.pushChunk(std::move(bytes));
  session.endInput();
  EXPECT_THROW(session.advance(1e300, 0), std::runtime_error);
}

TEST(WebSession, MissingConfigThrows) {
  EXPECT_THROW(mslam::replay::WebSession("/nonexistent/config.jsonc"),
               std::exception);
}
