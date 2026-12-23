#include "mslam/slam/SlamServer.hh"

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <grpcpp/grpcpp.h>
#include <gtest/gtest.h>
#include <limits>
#include <memory>
#include <optional>
#include <spdlog/spdlog.h>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

mslam::PointCloud cloudOf(std::size_t count) {
  mslam::PointCloud cloud;
  for (std::size_t i = 0; i < count; ++i) {
    cloud.emplace_back(static_cast<float>(i), 0.0F, 0.0F, 1.0F);
  }
  return cloud;
}

class FakeControl final : public mslam::ISlamControl {
public:
  void startProcessing() override { ++starts; }
  void stopProcessing() override { ++stops; }
  void requestReset() override { ++resets; }
  std::uint64_t requestSetPose(const mslam::AlignmentHint &hint,
                               bool has_z_in) override {
    poses.push_back(hint);
    has_z.push_back(has_z_in);
    return next_id++;
  }
  std::uint64_t requestSetMode(mslam::SlamMode mode) override {
    modes.push_back(mode);
    return next_id++;
  }
  std::optional<std::string> modeSwitchUnavailable() const override {
    return unavailable;
  }
  int starts = 0, stops = 0, resets = 0;
  std::uint64_t next_id = 1;
  std::vector<mslam::AlignmentHint> poses;
  std::vector<bool> has_z;
  std::vector<mslam::SlamMode> modes;
  std::optional<std::string> unavailable;
};

class FakeSensorStatus final : public mslam::ISensorStatus {
public:
  mslam::SensorStatus sensorStatus() const override { return status; }
  mslam::SensorStatus status;
};

class SlamServerTest : public ::testing::Test {
protected:
  SlamServerTest() : server_(spdlog::default_logger()) {}

  // The generated service interface is public on the base class.
  sensors::SlamService::Service &service() { return server_; }

  int mapPointCount() {
    sensors::Empty request;
    sensors::PointCloud3 response;
    EXPECT_TRUE(service().GetMap(nullptr, &request, &response).ok());
    return response.x_size();
  }

  mslam::SlamServer server_;
};

TEST_F(SlamServerTest, GetMapAccumulatesTheIncrements) {
  EXPECT_EQ(mapPointCount(), 0);
  server_.updateMapIncrement(cloudOf(3));
  server_.updateMapIncrement(cloudOf(4));
  EXPECT_EQ(mapPointCount(), 7);
}

TEST_F(SlamServerTest, ResetDropsTheAccumulatedMap) {
  server_.updateMapIncrement(cloudOf(3));
  ASSERT_EQ(mapPointCount(), 3);
  server_.reset();
  EXPECT_EQ(mapPointCount(), 0);
  // Increments published after the reset start a new history.
  server_.updateMapIncrement(cloudOf(2));
  EXPECT_EQ(mapPointCount(), 2);
}

TEST_F(SlamServerTest, ControlRpcsAreForwardedToTheControl) {
  sensors::Empty request;
  sensors::Empty response;

  // No control attached: the RPCs are accepted and ignored.
  EXPECT_TRUE(service().Start(nullptr, &request, &response).ok());

  FakeControl control;
  server_.setControl(&control);
  EXPECT_TRUE(service().Start(nullptr, &request, &response).ok());
  EXPECT_TRUE(service().Stop(nullptr, &request, &response).ok());
  EXPECT_TRUE(service().Reset(nullptr, &request, &response).ok());
  EXPECT_EQ(control.starts, 1);
  EXPECT_EQ(control.stops, 1);
  // The server only asks; the SLAM thread performs the reset.
  EXPECT_EQ(control.resets, 1);

  server_.setControl(nullptr);
  EXPECT_TRUE(service().Reset(nullptr, &request, &response).ok());
  EXPECT_EQ(control.resets, 1);
}

// ---------------------------------------------------------------------------
// StreamMap, through a real server and stub.

using Clock = std::chrono::steady_clock;
using Chunk = sensors::MapStreamChunk;

// Increment of `count` points whose x values are first, first + 1, ...
mslam::PointCloud runOf(std::size_t count, std::size_t first) {
  mslam::PointCloud cloud;
  cloud.reserve(count);
  for (std::size_t i = 0; i < count; ++i) {
    cloud.emplace_back(static_cast<float>(first + i), 0.0F, 0.0F, 1.0F);
  }
  return cloud;
}

// A server on a unix socket plus a stub connected to it.
class RunningServer {
public:
  RunningServer()
      : address_(address()), server(spdlog::default_logger(), address_) {
    server.start();
    stub = sensors::SlamService::NewStub(
        grpc::CreateChannel(address_, grpc::InsecureChannelCredentials()));
  }
  ~RunningServer() { server.stop(); }

  // Publishes `count` increments of `size` points (x continues the sequence).
  void publish(std::size_t count, std::size_t size) {
    for (std::size_t i = 0; i < count; ++i) {
      server.updateMapIncrement(runOf(size, next_x));
      next_x += size;
    }
  }

private:
  std::string address_;

public:
  mslam::SlamServer server;
  std::unique_ptr<sensors::SlamService::Stub> stub;
  std::size_t next_x = 0;

private:
  static std::string address() {
    static std::atomic<int> counter{0};
    return "unix:/tmp/mslam_test_" + std::to_string(::getpid()) + "_" +
           std::to_string(counter++) + ".sock";
  }
};

// One client stream. A deadline keeps a bug from hanging the test.
class MapStream {
public:
  MapStream(RunningServer &s, uint64_t epoch = 0, uint64_t start = 0,
            uint32_t max_points = 0) {
    context.set_deadline(std::chrono::system_clock::now() +
                         std::chrono::seconds(30));
    sensors::MapStreamRequest request;
    request.set_epoch(epoch);
    request.set_start_offset(start);
    request.set_max_points_per_chunk(max_points);
    reader = s.stub->StreamMap(&context, request);
  }
  ~MapStream() {
    context.TryCancel();
    finish();
  }

  // Finish() may be called once only.
  grpc::Status finish() {
    if (!finished) {
      status = reader->Finish();
      finished = true;
    }
    return status;
  }

  bool next(Chunk &chunk) { return reader->Read(&chunk); }

  // Reads chunks until one reports next_offset >= target.
  std::vector<Chunk> readUntil(uint64_t target) {
    std::vector<Chunk> chunks;
    Chunk chunk;
    while (next(chunk)) {
      chunks.push_back(chunk);
      if (chunk.next_offset() >= target && chunk.epoch() != 0 &&
          chunks.size() > 0) {
        break;
      }
    }
    return chunks;
  }

  grpc::ClientContext context;
  std::unique_ptr<grpc::ClientReader<Chunk>> reader;
  grpc::Status status;
  bool finished = false;
};

// The chunks must tile the offsets with no gap or duplicate and carry the x
// sequence 0, 1, 2, ... in order.
void expectSequence(const std::vector<Chunk> &chunks, uint64_t first_offset,
                    uint64_t last_offset, std::size_t first_x,
                    std::size_t total_points) {
  uint64_t offset = first_offset;
  std::size_t x = first_x;
  std::size_t points = 0;
  for (const auto &chunk : chunks) {
    EXPECT_EQ(chunk.first_offset(), offset);
    EXPECT_GE(chunk.next_offset(), chunk.first_offset());
    offset = chunk.next_offset();
    for (int i = 0; i < chunk.points().x_size(); ++i, ++x, ++points) {
      ASSERT_EQ(chunk.points().x(i), static_cast<float>(x));
    }
  }
  EXPECT_EQ(offset, last_offset);
  EXPECT_EQ(points, total_points);
}

TEST(SlamServerStreamMap, FirstMessageIsTheEmptyEpochChunk) {
  RunningServer rs;
  {
    MapStream stream(rs);
    Chunk chunk;
    ASSERT_TRUE(stream.next(chunk));
    EXPECT_NE(chunk.epoch(), 0U);
    EXPECT_EQ(chunk.first_offset(), 0U);
    EXPECT_EQ(chunk.next_offset(), 0U);
    EXPECT_EQ(chunk.points().x_size(), 0);
  }
  // Also when data is waiting: the first message is still the empty chunk.
  rs.publish(5, 10);
  MapStream stream(rs);
  Chunk chunk;
  ASSERT_TRUE(stream.next(chunk));
  EXPECT_EQ(chunk.first_offset(), 0U);
  EXPECT_EQ(chunk.next_offset(), 0U);
  EXPECT_EQ(chunk.points().x_size(), 0);
}

TEST(SlamServerStreamMap, StartFromZeroGetsEverythingInOrder) {
  RunningServer rs;
  rs.publish(40, 7);
  MapStream stream(rs);
  auto chunks = stream.readUntil(40);
  ASSERT_FALSE(chunks.empty());
  EXPECT_EQ(chunks.back().next_offset(), 40U);
  expectSequence(chunks, 0, 40, 0, 40 * 7);
}

TEST(SlamServerStreamMap, LiveClientGetsEveryIncrementEvenInBursts) {
  RunningServer rs;
  MapStream stream(rs);
  Chunk first;
  ASSERT_TRUE(stream.next(first));
  // A small chunk size and a pause per read make several increments pile up
  // between two reads, the case the old stream loses.
  constexpr std::size_t n = 300;
  std::thread publisher([&] {
    for (std::size_t i = 0; i < n; ++i) {
      rs.publish(1, 3);
      if (i % 50 == 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
    }
  });
  std::vector<Chunk> chunks{first};
  Chunk chunk;
  while (chunks.back().next_offset() < n && stream.next(chunk)) {
    chunks.push_back(chunk);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  publisher.join();
  expectSequence(chunks, 0, n, 0, n * 3);
}

TEST(SlamServerStreamMap, TwoClientsAtDifferentSpeedsGetTheFullSequence) {
  RunningServer rs;
  MapStream fast(rs, 0, 0, 10);
  MapStream slow(rs, 0, 0, 10);
  constexpr std::size_t n = 200;
  std::thread publisher([&] {
    for (std::size_t i = 0; i < n; ++i) {
      rs.publish(1, 10);
      std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
  });
  std::vector<Chunk> fast_chunks, slow_chunks;
  std::thread fast_reader([&] { fast_chunks = fast.readUntil(n); });
  std::thread slow_reader([&] {
    Chunk chunk;
    while (slow.next(chunk)) {
      slow_chunks.push_back(chunk);
      std::this_thread::sleep_for(std::chrono::milliseconds(3));
      if (chunk.next_offset() >= n) {
        break;
      }
    }
  });
  publisher.join();
  fast_reader.join();
  slow_reader.join();
  expectSequence(fast_chunks, 0, n, 0, n * 10);
  expectSequence(slow_chunks, 0, n, 0, n * 10);
}

TEST(SlamServerStreamMap, BatchingRespectsTheRequestedBound) {
  RunningServer rs;
  rs.publish(10, 100);
  MapStream stream(rs, 0, 0, 250);
  auto chunks = stream.readUntil(10);
  expectSequence(chunks, 0, 10, 0, 1000);
  // First message is the empty one, then 2 increments (200 points) a chunk.
  ASSERT_EQ(chunks.size(), 6U);
  for (std::size_t i = 1; i < chunks.size(); ++i) {
    EXPECT_EQ(chunks[i].points().x_size(), 200);
  }
}

TEST(SlamServerStreamMap, DefaultBoundIs65536Points) {
  RunningServer rs;
  rs.publish(5, 30000);
  MapStream stream(rs);
  auto chunks = stream.readUntil(5);
  expectSequence(chunks, 0, 5, 0, 150000);
  // 30000 + 30000 fits, a third increment would exceed 65536.
  ASSERT_EQ(chunks.size(), 4U);
  EXPECT_EQ(chunks[1].points().x_size(), 60000);
  EXPECT_EQ(chunks[2].points().x_size(), 60000);
  EXPECT_EQ(chunks[3].points().x_size(), 30000);
}

TEST(SlamServerStreamMap, RequestsAbove200000AreLowered) {
  RunningServer rs;
  rs.publish(4, 90000);
  MapStream stream(rs, 0, 0, 5000000);
  auto chunks = stream.readUntil(4);
  expectSequence(chunks, 0, 4, 0, 360000);
  // Two increments (180000 points) fit under 200000, three do not.
  ASSERT_EQ(chunks.size(), 3U);
  EXPECT_EQ(chunks[1].points().x_size(), 180000);
  EXPECT_EQ(chunks[2].points().x_size(), 180000);
}

TEST(SlamServerStreamMap, OversizedIncrementGoesAlone) {
  RunningServer rs;
  rs.publish(1, 10);
  rs.publish(1, 500);
  rs.publish(1, 10);
  MapStream stream(rs, 0, 0, 100);
  auto chunks = stream.readUntil(3);
  expectSequence(chunks, 0, 3, 0, 520);
  ASSERT_EQ(chunks.size(), 4U);
  EXPECT_EQ(chunks[1].points().x_size(), 10);
  EXPECT_EQ(chunks[2].points().x_size(), 500);
  EXPECT_EQ(chunks[3].points().x_size(), 10);
}

TEST(SlamServerStreamMap, EmptyIncrementsAdvanceOffsetsWithoutAMessage) {
  RunningServer rs;
  // Published before the client connects: covered by the chunk's range.
  rs.server.updateMapIncrement(mslam::PointCloud{});
  rs.publish(1, 5);
  rs.server.updateMapIncrement(mslam::PointCloud{});
  rs.publish(1, 5);
  {
    MapStream stream(rs);
    auto chunks = stream.readUntil(4);
    ASSERT_EQ(chunks.size(), 2U);
    EXPECT_EQ(chunks[1].first_offset(), 0U);
    EXPECT_EQ(chunks[1].next_offset(), 4U);
    EXPECT_EQ(chunks[1].points().x_size(), 10);
  }
  // Published while connected: no message of their own, the next chunk starts
  // after them.
  MapStream stream(rs, 0, 0, 0);
  Chunk chunk;
  ASSERT_TRUE(stream.next(chunk));
  auto drained = stream.readUntil(4);
  rs.server.updateMapIncrement(mslam::PointCloud{});
  rs.server.updateMapIncrement(mslam::PointCloud{});
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  rs.publish(1, 4);
  ASSERT_TRUE(stream.next(chunk));
  EXPECT_EQ(chunk.points().x_size(), 4);
  EXPECT_EQ(chunk.first_offset(), 6U);
  EXPECT_EQ(chunk.next_offset(), 7U);
}

TEST(SlamServerStreamMap, ResumeContinuesWithoutDuplicates) {
  RunningServer rs;
  rs.publish(10, 5);
  uint64_t epoch = 0;
  std::vector<Chunk> before;
  {
    MapStream stream(rs, 0, 0, 5); // one increment per chunk
    before = stream.readUntil(4);
    epoch = before.front().epoch();
  }
  ASSERT_EQ(before.back().next_offset(), 4U);
  expectSequence(before, 0, 4, 0, 20);

  MapStream resumed(rs, epoch, 4, 5);
  auto after = resumed.readUntil(10);
  ASSERT_FALSE(after.empty());
  EXPECT_EQ(after.front().epoch(), epoch);
  EXPECT_EQ(after.front().first_offset(), 4U);
  EXPECT_EQ(after.front().next_offset(), 4U);
  EXPECT_EQ(after.front().points().x_size(), 0);
  expectSequence(after, 4, 10, 20, 30);
}

TEST(SlamServerStreamMap, WrongOrZeroEpochStartsAtZero) {
  RunningServer rs;
  rs.publish(6, 4);
  uint64_t epoch = 0;
  {
    MapStream probe(rs);
    Chunk chunk;
    ASSERT_TRUE(probe.next(chunk));
    epoch = chunk.epoch();
  }
  for (uint64_t wrong : {uint64_t{0}, epoch + 1, epoch ^ 0xff}) {
    MapStream stream(rs, wrong, 3);
    auto chunks = stream.readUntil(6);
    ASSERT_FALSE(chunks.empty());
    EXPECT_EQ(chunks.front().epoch(), epoch);
    EXPECT_EQ(chunks.front().first_offset(), 0U);
    EXPECT_EQ(chunks.front().next_offset(), 0U);
    expectSequence(chunks, 0, 6, 0, 24);
  }
}

TEST(SlamServerStreamMap, OffsetPastTheEndIsClamped) {
  RunningServer rs;
  rs.publish(10, 3);
  uint64_t epoch = 0;
  {
    MapStream probe(rs);
    Chunk chunk;
    ASSERT_TRUE(probe.next(chunk));
    epoch = chunk.epoch();
  }
  MapStream stream(rs, epoch, 1000);
  Chunk chunk;
  ASSERT_TRUE(stream.next(chunk));
  EXPECT_EQ(chunk.first_offset(), 10U);
  EXPECT_EQ(chunk.next_offset(), 10U);
  rs.publish(1, 2);
  ASSERT_TRUE(stream.next(chunk));
  EXPECT_EQ(chunk.first_offset(), 10U);
  EXPECT_EQ(chunk.next_offset(), 11U);
  EXPECT_EQ(chunk.points().x_size(), 2);
}

TEST(SlamServerStreamMap, ResetIsAnnouncedAtOnceAndOffsetsRestart) {
  RunningServer rs;
  MapStream stream(rs);
  Chunk first;
  ASSERT_TRUE(stream.next(first));
  rs.publish(3, 4);
  auto chunks = stream.readUntil(3);
  expectSequence(chunks, 0, 3, 0, 12);

  rs.server.reset();
  Chunk announce;
  ASSERT_TRUE(stream.next(announce)); // arrives without a new increment
  EXPECT_NE(announce.epoch(), first.epoch());
  EXPECT_NE(announce.epoch(), 0U);
  EXPECT_EQ(announce.first_offset(), 0U);
  EXPECT_EQ(announce.next_offset(), 0U);
  EXPECT_EQ(announce.points().x_size(), 0);

  rs.next_x = 100;
  rs.publish(2, 4);
  auto after = stream.readUntil(2);
  for (const auto &chunk : after) {
    EXPECT_EQ(chunk.epoch(), announce.epoch());
  }
  expectSequence(after, 0, 2, 100, 8);
}

TEST(SlamServerStreamMap, ResumeWithTheOldEpochAfterAResetStartsAtZero) {
  RunningServer rs;
  rs.publish(5, 2);
  uint64_t old_epoch = 0;
  {
    MapStream probe(rs);
    Chunk chunk;
    ASSERT_TRUE(probe.next(chunk));
    old_epoch = chunk.epoch();
  }
  rs.server.reset();
  rs.next_x = 0;
  rs.publish(2, 2);
  MapStream stream(rs, old_epoch, 5);
  auto chunks = stream.readUntil(2);
  EXPECT_NE(chunks.front().epoch(), old_epoch);
  EXPECT_EQ(chunks.front().next_offset(), 0U);
  expectSequence(chunks, 0, 2, 0, 4);
}

TEST(SlamServerStreamMap, EpochsDifferBetweenServerInstances) {
  uint64_t epochs[2] = {0, 0};
  for (auto &epoch : epochs) {
    RunningServer rs;
    MapStream stream(rs);
    Chunk chunk;
    ASSERT_TRUE(stream.next(chunk));
    epoch = chunk.epoch();
  }
  EXPECT_NE(epochs[0], 0U);
  EXPECT_NE(epochs[1], 0U);
  EXPECT_NE(epochs[0], epochs[1]);
}

TEST(SlamServerStreamMap, StreamEndsWhenTheServerStops) {
  RunningServer rs;
  MapStream stream(rs);
  Chunk chunk;
  ASSERT_TRUE(stream.next(chunk));
  const auto begin = Clock::now();
  std::thread stopper([&] { rs.server.stop(); });
  while (stream.next(chunk)) {
  }
  stopper.join();
  EXPECT_LT(Clock::now() - begin, std::chrono::seconds(3));
  EXPECT_TRUE(stream.finish().ok());
}

TEST(SlamServerStreamMap, StreamEndsOnClientCancelAndStopIsPrompt) {
  RunningServer rs;
  MapStream stream(rs);
  Chunk chunk;
  ASSERT_TRUE(stream.next(chunk));
  stream.context.TryCancel();
  EXPECT_FALSE(stream.next(chunk));
  // Give the handler a poll period to notice, then stop() must not wait on it.
  std::this_thread::sleep_for(std::chrono::milliseconds(250));
  const auto begin = Clock::now();
  rs.server.stop();
  EXPECT_LT(Clock::now() - begin, std::chrono::seconds(2));
}

TEST(SlamServerStreamMap, ABlockedClientDoesNotBlockThePublisherOrOthers) {
  RunningServer rs;
  MapStream stalled(rs, 0, 0, 0);
  Chunk first;
  ASSERT_TRUE(stalled.next(first));
  // The stalled client never reads again: its Write blocks once the transport
  // window is full while a large backlog builds up behind it.
  MapStream healthy(rs);
  Chunk chunk;
  ASSERT_TRUE(healthy.next(chunk));

  constexpr std::size_t n = 200;
  std::chrono::nanoseconds worst{0};
  std::vector<Chunk> healthy_chunks;
  std::thread reader([&] { healthy_chunks = healthy.readUntil(n); });
  for (std::size_t i = 0; i < n; ++i) {
    const auto begin = Clock::now();
    rs.publish(1, 20000);
    worst =
        std::max(worst, std::chrono::duration_cast<std::chrono::nanoseconds>(
                            Clock::now() - begin));
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  reader.join();
  // Building a 20000-point increment is included; a lock held across a
  // blocked Write would stall for seconds.
  EXPECT_LT(worst, std::chrono::milliseconds(250));
  expectSequence(healthy_chunks, 0, n, 0, n * 20000);
}

// ---------------------------------------------------------------------------
// Sensor link status.

using namespace std::chrono_literals;

TEST(SensorLinkClassification, NoLinkIsDisconnectedWhateverTheAges) {
  EXPECT_EQ(mslam::classifySensorLink(false, std::nullopt, std::nullopt),
            mslam::SensorLink::Disconnected);
  EXPECT_EQ(mslam::classifySensorLink(false, 10ms, 10ms),
            mslam::SensorLink::Disconnected);
}

TEST(SensorLinkClassification, ConnectedWithoutSamplesIsIdle) {
  // A paused playback server: connected, nothing arrives.
  EXPECT_EQ(mslam::classifySensorLink(true, std::nullopt, std::nullopt),
            mslam::SensorLink::ConnectedIdle);
}

TEST(SensorLinkClassification, StreamingNeedsBothStreamsFresh) {
  EXPECT_EQ(mslam::classifySensorLink(true, 48ms, 5ms),
            mslam::SensorLink::Streaming);
  // The limit itself still counts as arriving.
  EXPECT_EQ(mslam::classifySensorLink(true, mslam::kSensorStreamingMaxAge, 0ms),
            mslam::SensorLink::Streaming);
  EXPECT_EQ(mslam::classifySensorLink(true, 48ms, std::nullopt),
            mslam::SensorLink::ConnectedIdle);
  EXPECT_EQ(mslam::classifySensorLink(true, std::nullopt, 5ms),
            mslam::SensorLink::ConnectedIdle);
  EXPECT_EQ(
      mslam::classifySensorLink(true, mslam::kSensorStreamingMaxAge + 1ms, 5ms),
      mslam::SensorLink::ConnectedIdle);
  EXPECT_EQ(mslam::classifySensorLink(true, 48ms, 10s),
            mslam::SensorLink::ConnectedIdle);
}

TEST_F(SlamServerTest, StatusIsUnknownWithoutASensorStatusSource) {
  sensors::Empty request;
  sensors::SlamStatus response;
  ASSERT_TRUE(service().GetStatus(nullptr, &request, &response).ok());
  EXPECT_EQ(response.sensor_link(), sensors::SENSOR_LINK_UNKNOWN);
  EXPECT_TRUE(response.sensor_address().empty());
  EXPECT_EQ(response.scan_age_ms(), -1);
  EXPECT_EQ(response.imu_age_ms(), -1);
  // No pose-graph back end reported: odometry, nothing in the graph.
  EXPECT_EQ(response.strategy(), sensors::SLAM_STRATEGY_ODOMETRY);
  EXPECT_EQ(response.graph_version(), 0U);
  EXPECT_EQ(response.keyframes(), 0U);
  EXPECT_EQ(response.loop_closures(), 0U);
}

TEST_F(SlamServerTest, StatusReportsThePoseGraph) {
  sensors::Empty request;
  sensors::SlamStatus response;
  server_.updateGraphStatus({.strategy = mslam::SlamStrategy::PoseGraph,
                             .graph_version = 42,
                             .keyframes = 17,
                             .loop_closures = 3});
  ASSERT_TRUE(service().GetStatus(nullptr, &request, &response).ok());
  EXPECT_EQ(response.strategy(), sensors::SLAM_STRATEGY_POSE_GRAPH);
  EXPECT_EQ(response.graph_version(), 42U);
  EXPECT_EQ(response.keyframes(), 17U);
  EXPECT_EQ(response.loop_closures(), 3U);

  // The sensor link part is independent of it.
  EXPECT_EQ(response.sensor_link(), sensors::SENSOR_LINK_UNKNOWN);

  server_.updateGraphStatus({});
  ASSERT_TRUE(service().GetStatus(nullptr, &request, &response).ok());
  EXPECT_EQ(response.strategy(), sensors::SLAM_STRATEGY_ODOMETRY);
  EXPECT_EQ(response.graph_version(), 0U);
}

TEST_F(SlamServerTest, StatusReportsTheMappingModeByDefault) {
  sensors::Empty request;
  sensors::SlamStatus response;
  ASSERT_TRUE(service().GetStatus(nullptr, &request, &response).ok());
  EXPECT_EQ(response.mode(), sensors::SLAM_MODE_MAPPING);
}

TEST_F(SlamServerTest, StatusFollowsUpdateMode) {
  sensors::Empty request;
  sensors::SlamStatus response;
  server_.updateMode(mslam::SlamMode::Localization);
  ASSERT_TRUE(service().GetStatus(nullptr, &request, &response).ok());
  EXPECT_EQ(response.mode(), sensors::SLAM_MODE_LOCALIZATION);
  // Independent of the graph status and of a reset.
  server_.updateGraphStatus({});
  server_.reset();
  ASSERT_TRUE(service().GetStatus(nullptr, &request, &response).ok());
  EXPECT_EQ(response.mode(), sensors::SLAM_MODE_LOCALIZATION);
  EXPECT_EQ(response.strategy(), sensors::SLAM_STRATEGY_ODOMETRY);
  server_.updateMode(mslam::SlamMode::Mapping);
  ASSERT_TRUE(service().GetStatus(nullptr, &request, &response).ok());
  EXPECT_EQ(response.mode(), sensors::SLAM_MODE_MAPPING);
}

TEST_F(SlamServerTest, AccumulatedMapIsWhatGetMapServes) {
  EXPECT_TRUE(server_.accumulatedMap().empty());

  // More chunks than one lock acquisition copies, so the sliced copy is used.
  std::size_t expected_points = 0;
  for (std::size_t i = 0; i < 2500; ++i) {
    server_.updateMapIncrement(cloudOf(1 + i % 3));
    expected_points += 1 + i % 3;
  }
  server_.updateMapIncrement(std::make_shared<const mslam::PointCloud>(
      mslam::PointCloud{{7.0F, 8.0F, 9.0F, 10.0F}}));
  ++expected_points;

  const auto map = server_.accumulatedMap();
  ASSERT_EQ(map.size(), expected_points);
  EXPECT_EQ(map.back().x, 7.0F);

  sensors::Empty request;
  sensors::PointCloud3 served;
  ASSERT_TRUE(service().GetMap(nullptr, &request, &served).ok());
  ASSERT_EQ(static_cast<std::size_t>(served.x_size()), map.size());
  for (std::size_t i = 0; i < map.size(); ++i) {
    ASSERT_EQ(served.x(static_cast<int>(i)), map[i].x) << i;
    ASSERT_EQ(served.y(static_cast<int>(i)), map[i].y) << i;
    ASSERT_EQ(served.z(static_cast<int>(i)), map[i].z) << i;
  }

  server_.reset();
  EXPECT_TRUE(server_.accumulatedMap().empty());
}

TEST_F(SlamServerTest, ASharedIncrementIsStoredWithoutACopy) {
  const auto cloud = std::make_shared<const mslam::PointCloud>(
      mslam::PointCloud{{1.0F, 2.0F, 3.0F, 4.0F}});
  server_.updateMapIncrement(cloud);
  // The server holds the very object (history + latest increment).
  EXPECT_GE(cloud.use_count(), 2);
  sensors::Empty request;
  sensors::PointCloud3 map;
  ASSERT_TRUE(service().GetMap(nullptr, &request, &map).ok());
  EXPECT_EQ(map.x_size(), 1);
}

TEST_F(SlamServerTest, StatusReportsTheSensorLink) {
  sensors::Empty request;
  sensors::SlamStatus response;
  auto source = std::make_shared<FakeSensorStatus>();
  server_.setSensorStatus(source);

  source->status = {.link = mslam::SensorLink::Streaming,
                    .address = "10.0.0.2:50051",
                    .scan_age = 48ms,
                    .imu_age = 5ms};
  ASSERT_TRUE(service().GetStatus(nullptr, &request, &response).ok());
  EXPECT_EQ(response.sensor_link(), sensors::SENSOR_LINK_STREAMING);
  EXPECT_EQ(response.sensor_address(), "10.0.0.2:50051");
  EXPECT_EQ(response.scan_age_ms(), 48);
  EXPECT_EQ(response.imu_age_ms(), 5);

  source->status = {.link = mslam::SensorLink::ConnectedIdle,
                    .address = "10.0.0.2:50051",
                    .scan_age = 90'000ms};
  ASSERT_TRUE(service().GetStatus(nullptr, &request, &response).ok());
  EXPECT_EQ(response.sensor_link(), sensors::SENSOR_LINK_CONNECTED_IDLE);
  EXPECT_EQ(response.scan_age_ms(), 90'000);
  EXPECT_EQ(response.imu_age_ms(), -1);

  source->status = {.link = mslam::SensorLink::Disconnected};
  ASSERT_TRUE(service().GetStatus(nullptr, &request, &response).ok());
  EXPECT_EQ(response.sensor_link(), sensors::SENSOR_LINK_DISCONNECTED);

  source->status = {.link = mslam::SensorLink::NotApplicable,
                    .address = "local"};
  ASSERT_TRUE(service().GetStatus(nullptr, &request, &response).ok());
  EXPECT_EQ(response.sensor_link(), sensors::SENSOR_LINK_NOT_APPLICABLE);
  EXPECT_EQ(response.sensor_address(), "local");

  // An age beyond int32 saturates instead of wrapping.
  source->status = {.link = mslam::SensorLink::ConnectedIdle,
                    .scan_age = std::chrono::hours(24 * 60)};
  ASSERT_TRUE(service().GetStatus(nullptr, &request, &response).ok());
  EXPECT_EQ(response.scan_age_ms(), std::numeric_limits<int32_t>::max());

  server_.setSensorStatus(nullptr);
  ASSERT_TRUE(service().GetStatus(nullptr, &request, &response).ok());
  EXPECT_EQ(response.sensor_link(), sensors::SENSOR_LINK_UNKNOWN);
}

TEST(SlamServerStatus, ReportsTheModeOverTheWire) {
  RunningServer rs;
  const auto get = [&] {
    grpc::ClientContext context;
    context.set_deadline(std::chrono::system_clock::now() + 5s);
    sensors::SlamStatus status;
    EXPECT_TRUE(rs.stub->GetStatus(&context, sensors::Empty{}, &status).ok());
    return status;
  };
  EXPECT_EQ(get().mode(), sensors::SLAM_MODE_MAPPING);
  rs.server.updateMode(mslam::SlamMode::Localization);
  EXPECT_EQ(get().mode(), sensors::SLAM_MODE_LOCALIZATION);
  rs.server.updateMode(mslam::SlamMode::Mapping);
  EXPECT_EQ(get().mode(), sensors::SLAM_MODE_MAPPING);
}

TEST(SlamServerStatus, IsServedOverTheWire) {
  RunningServer rs;
  const auto get = [&] {
    grpc::ClientContext context;
    context.set_deadline(std::chrono::system_clock::now() + 5s);
    sensors::SlamStatus status;
    EXPECT_TRUE(rs.stub->GetStatus(&context, sensors::Empty{}, &status).ok());
    return status;
  };
  EXPECT_EQ(get().sensor_link(), sensors::SENSOR_LINK_UNKNOWN);

  auto source = std::make_shared<FakeSensorStatus>();
  source->status = {.link = mslam::SensorLink::Streaming,
                    .address = "sensor:50051",
                    .scan_age = 10ms,
                    .imu_age = 2ms};
  rs.server.setSensorStatus(source);
  auto status = get();
  EXPECT_EQ(status.sensor_link(), sensors::SENSOR_LINK_STREAMING);
  EXPECT_EQ(status.sensor_address(), "sensor:50051");

  source->status = {.link = mslam::SensorLink::Disconnected,
                    .address = "sensor:50051"};
  EXPECT_EQ(get().sensor_link(), sensors::SENSOR_LINK_DISCONNECTED);
}

// The confidence of the latest scan and the last window, over the wire: absent
// before the first scan, the fields as stored (covariances row-major), and
// absent again after a reset.
TEST(SlamServerStatus, CarriesTheConfidenceOverTheWire) {
  RunningServer rs;
  const auto get = [&] {
    grpc::ClientContext context;
    context.set_deadline(std::chrono::system_clock::now() + 5s);
    sensors::SlamStatus status;
    EXPECT_TRUE(rs.stub->GetStatus(&context, sensors::Empty{}, &status).ok());
    return status;
  };
  EXPECT_FALSE(get().has_confidence());
  EXPECT_FALSE(get().has_confidence_window());

  mslam::ConfidenceStatus status;
  mslam::ScanConfidenceStatus &scan = status.scan.emplace();
  scan.scan = 42;
  scan.stamp_ns = 1'700'000'000'123'456'789;
  mslam::RegistrationConfidence &c = scan.confidence;
  c.valid = true;
  c.dimension = 24;
  const auto group = [](std::string name, std::size_t residuals, double share,
                        double pose_share, double consistency) {
    mslam::ConfidenceGroup g;
    g.name = std::move(name);
    g.residuals = residuals;
    g.share = share;
    g.pose_share = pose_share;
    g.redundancy = static_cast<double>(residuals) - share;
    g.consistency = consistency;
    return g;
  };
  c.groups = {group("lidar", 1000, 5.5, 5.5, 1.02),
              group("imu", 15, 15.0, 0.4, 0.9),
              group("imu_prior", 9, 3.5, 0.1, 1.1),
              group("wheel_odometry", 3, 2.0, 1.5, 0.7)};
  c.groups[0].translation_information = Eigen::Vector3d(50.0, 100.0, 300.0);
  c.groups[0].rotation_directions << 0.0, 1.0, 0.0, //
      1.0, 0.0, 0.0,                                //
      0.0, 0.0, 1.0;
  c.variance_factor = 1e-4; // sigma0 0.01 m
  c.sigma_translation_max = 0.0012;
  c.sigma_translation_axis = Eigen::Vector3d(1.0, 0.0, 0.0);
  c.sigma_rotation_max = 4e-4;
  c.sigma_rotation_axis = Eigen::Vector3d(0.0, 0.0, 1.0);
  c.translation_information = Eigen::Vector3d(0.05, 0.1, 0.3);
  c.translation_directions = Eigen::Matrix3d::Identity();
  c.rotation_information = Eigen::Vector3d(0.2, 0.5, 1.0);
  c.rotation_directions << 0.0, 1.0, 0.0, //
      1.0, 0.0, 0.0,                      //
      0.0, 0.0, 1.0;
  for (int r = 0; r < 6; ++r) {
    for (int k = 0; k < 6; ++k) {
      c.sensor_covariance(r, k) = 10.0 * r + k;
      scan.published_pose_covariance(r, k) = 100.0 * r + k;
    }
  }
  status.window = mslam::ConfidenceWindow{21, 40, {}};
  status.window->summary.scans = 20;
  status.window->summary.valid = 19;
  status.window->summary.sigma_t_max_mm = 2.5;
  status.window->summary.loc_t_min = 0.02;
  status.window->summary.loc_t_min_scan = 33;
  status.window->summary.weak_scans = 3;
  status.window->summary.gates = {0.04, 0.2};
  status.window->summary.groups = {{"lidar", 5.5, 4.2, 1.01},
                                   {"imu", 0.45, 0.1, 0.9},
                                   {"wheel_odometry", 1.0, 0.8, 0.7}};
  rs.server.updateConfidence(status);

  const sensors::SlamStatus got = get();
  ASSERT_TRUE(got.has_confidence());
  const auto &wire = got.confidence();
  EXPECT_EQ(wire.scan(), 42U);
  EXPECT_EQ(wire.stamp_ns(), 1'700'000'000'123'456'789);
  EXPECT_TRUE(wire.valid());
  EXPECT_FALSE(wire.degenerate());
  EXPECT_DOUBLE_EQ(wire.sigma_position_m(), 0.0012);
  ASSERT_EQ(wire.sigma_position_axis_size(), 3);
  EXPECT_DOUBLE_EQ(wire.sigma_position_axis(0), 1.0);
  EXPECT_DOUBLE_EQ(wire.sigma_rotation_rad(), 4e-4);
  EXPECT_DOUBLE_EQ(wire.sigma_rotation_axis(2), 1.0);
  ASSERT_EQ(wire.groups_size(), 4);
  EXPECT_EQ(wire.groups(0).name(), "lidar");
  EXPECT_EQ(wire.groups(0).residuals(), 1000U);
  EXPECT_DOUBLE_EQ(wire.groups(0).share(), 5.5);
  EXPECT_DOUBLE_EQ(wire.groups(0).pose_share(), 5.5);
  EXPECT_DOUBLE_EQ(wire.groups(0).redundancy(), 994.5);
  EXPECT_DOUBLE_EQ(wire.groups(0).consistency(), 1.02);
  ASSERT_EQ(wire.groups(0).translation_information_size(), 3);
  EXPECT_DOUBLE_EQ(wire.groups(0).translation_information(2), 300.0);
  ASSERT_EQ(wire.groups(0).rotation_directions_size(), 9);
  EXPECT_DOUBLE_EQ(wire.groups(0).rotation_directions(1), 1.0); // (0, 1, 0)
  EXPECT_EQ(wire.groups(1).name(), "imu");
  EXPECT_DOUBLE_EQ(wire.groups(1).pose_share(), 0.4);
  EXPECT_EQ(wire.groups(2).name(), "imu_prior");
  // A group name the server knows nothing about goes out as it is.
  EXPECT_EQ(wire.groups(3).name(), "wheel_odometry");
  EXPECT_DOUBLE_EQ(wire.groups(3).consistency(), 0.7);
  EXPECT_DOUBLE_EQ(wire.sigma0_m(), 0.01);
  ASSERT_EQ(wire.translation_information_size(), 3);
  EXPECT_DOUBLE_EQ(wire.translation_information(0), 0.05);
  ASSERT_EQ(wire.rotation_directions_size(), 9);
  // Direction 0 (the first column) is (0, 1, 0).
  EXPECT_DOUBLE_EQ(wire.rotation_directions(0), 0.0);
  EXPECT_DOUBLE_EQ(wire.rotation_directions(1), 1.0);
  EXPECT_DOUBLE_EQ(wire.rotation_directions(2), 0.0);
  ASSERT_EQ(wire.sensor_covariance_size(), 36);
  ASSERT_EQ(wire.pose_covariance_size(), 36);
  // Row-major: element (1, 2) is entry 8.
  EXPECT_DOUBLE_EQ(wire.sensor_covariance(8), 12.0);
  EXPECT_DOUBLE_EQ(wire.pose_covariance(8), 102.0);
  EXPECT_DOUBLE_EQ(wire.pose_covariance(35), 505.0);

  ASSERT_TRUE(got.has_confidence_window());
  const auto &window = got.confidence_window();
  EXPECT_EQ(window.first_scan(), 21U);
  EXPECT_EQ(window.last_scan(), 40U);
  EXPECT_EQ(window.scans(), 20U);
  EXPECT_EQ(window.valid(), 19U);
  EXPECT_DOUBLE_EQ(window.sigma_position_max_m(), 0.0025);
  EXPECT_DOUBLE_EQ(window.translation_localizability_min(), 0.02);
  EXPECT_EQ(window.translation_localizability_min_scan(), 33U);
  EXPECT_EQ(window.weak_localizability_scans(), 3U);
  EXPECT_DOUBLE_EQ(window.translation_localizability_gate(), 0.04);
  EXPECT_DOUBLE_EQ(window.rotation_localizability_gate(), 0.2);
  ASSERT_EQ(window.groups_size(), 3);
  EXPECT_EQ(window.groups(0).name(), "lidar");
  EXPECT_DOUBLE_EQ(window.groups(0).pose_share_median(), 5.5);
  EXPECT_DOUBLE_EQ(window.groups(0).pose_share_min(), 4.2);
  EXPECT_DOUBLE_EQ(window.groups(0).consistency_median(), 1.01);
  EXPECT_EQ(window.groups(1).name(), "imu");
  // Any group name goes out as it is.
  EXPECT_EQ(window.groups(2).name(), "wheel_odometry");
  EXPECT_DOUBLE_EQ(window.groups(2).consistency_median(), 0.7);

  // An invalid scan carries its identity only.
  status.scan->confidence.valid = false;
  rs.server.updateConfidence(status);
  const auto invalid = get().confidence();
  EXPECT_FALSE(invalid.valid());
  EXPECT_EQ(invalid.scan(), 42U);
  EXPECT_EQ(invalid.sensor_covariance_size(), 0);

  rs.server.reset();
  EXPECT_FALSE(get().has_confidence());
  EXPECT_FALSE(get().has_confidence_window());
}

// ---------------------------------------------------------------------------
// SetPose, SetMode and the localization status, over the wire.

sensors::SetPoseRequest poseRequest() {
  sensors::SetPoseRequest request;
  request.set_x(1.5);
  request.set_y(-2.0);
  request.set_z(0.25);
  request.set_heading(0.5);
  request.set_position_sigma_m(0.3);
  request.set_heading_sigma_rad(0.2);
  return request;
}

// The control must outlive the server's handlers: declared first, destroyed
// last (the server stops in the RunningServer's destructor).
struct ControlledServer {
  ControlledServer() {
    server.server.setControl(&control);
    server.server.updateMode(mslam::SlamMode::Localization);
  }
  ~ControlledServer() { server.server.setControl(nullptr); }

  grpc::Status setPose(const sensors::SetPoseRequest &request,
                       sensors::SetPoseReply *reply = nullptr) {
    grpc::ClientContext context;
    context.set_deadline(std::chrono::system_clock::now() + 5s);
    sensors::SetPoseReply scratch;
    return server.stub->SetPose(&context, request, reply ? reply : &scratch);
  }
  grpc::Status setMode(sensors::SlamMode mode,
                       sensors::SetModeReply *reply = nullptr) {
    grpc::ClientContext context;
    context.set_deadline(std::chrono::system_clock::now() + 5s);
    sensors::SetModeRequest request;
    request.set_mode(mode);
    sensors::SetModeReply scratch;
    return server.stub->SetMode(&context, request, reply ? reply : &scratch);
  }
  sensors::SlamStatus status() {
    grpc::ClientContext context;
    context.set_deadline(std::chrono::system_clock::now() + 5s);
    sensors::SlamStatus out;
    EXPECT_TRUE(server.stub->GetStatus(&context, sensors::Empty{}, &out).ok());
    return out;
  }

  FakeControl control;
  RunningServer server;
};

TEST(SlamServerControl, SetPoseAndSetModeAreUnavailableWithoutAControl) {
  RunningServer rs;
  rs.server.updateMode(mslam::SlamMode::Localization);
  grpc::ClientContext pose_context;
  sensors::SetPoseReply pose_reply;
  EXPECT_EQ(
      rs.stub->SetPose(&pose_context, poseRequest(), &pose_reply).error_code(),
      grpc::StatusCode::UNAVAILABLE);
  grpc::ClientContext mode_context;
  sensors::SetModeRequest mode_request;
  mode_request.set_mode(sensors::SLAM_MODE_MAPPING);
  sensors::SetModeReply mode_reply;
  EXPECT_EQ(
      rs.stub->SetMode(&mode_context, mode_request, &mode_reply).error_code(),
      grpc::StatusCode::UNAVAILABLE);
  // The absence of a control is the first answer, even for a bad request.
  grpc::ClientContext bad_context;
  auto bad = poseRequest();
  bad.set_x(std::nan(""));
  EXPECT_EQ(rs.stub->SetPose(&bad_context, bad, &pose_reply).error_code(),
            grpc::StatusCode::UNAVAILABLE);
  EXPECT_EQ(pose_reply.request_id(), 0U);

  // The existing Start, Stop and Reset stay silent OK (documented, unchanged).
  sensors::Empty empty;
  auto &service = static_cast<sensors::SlamService::Service &>(rs.server);
  EXPECT_TRUE(service.Start(nullptr, &empty, &empty).ok());
  EXPECT_TRUE(service.Reset(nullptr, &empty, &empty).ok());
}

TEST(SlamServerControl, SetPoseRefusesBadValuesBeforeTheMode) {
  ControlledServer cs;
  const auto expect_invalid = [&](auto edit) {
    auto request = poseRequest();
    edit(request);
    EXPECT_EQ(cs.setPose(request).error_code(),
              grpc::StatusCode::INVALID_ARGUMENT);
  };
  const double inf = std::numeric_limits<double>::infinity();
  expect_invalid([&](auto &r) { r.set_x(std::nan("")); });
  expect_invalid([&](auto &r) { r.set_y(inf); });
  expect_invalid([&](auto &r) { r.set_z(-inf); });
  expect_invalid([&](auto &r) { r.set_heading(std::nan("")); });
  expect_invalid([&](auto &r) { r.set_position_sigma_m(-0.1); });
  expect_invalid([&](auto &r) { r.set_heading_sigma_rad(-1e-9); });
  expect_invalid([&](auto &r) { r.set_position_sigma_m(inf); });
  // A non-finite z that is not given (cleared) is no error; zero sigmas are.
  auto request = poseRequest();
  request.clear_z();
  request.set_position_sigma_m(0.0);
  request.set_heading_sigma_rad(0.0);
  EXPECT_TRUE(cs.setPose(request).ok());

  // The mode check comes after the values: a bad request in mapping is still
  // INVALID_ARGUMENT.
  cs.server.server.updateMode(mslam::SlamMode::Mapping);
  auto bad = poseRequest();
  bad.set_x(std::nan(""));
  EXPECT_EQ(cs.setPose(bad).error_code(), grpc::StatusCode::INVALID_ARGUMENT);
  EXPECT_EQ(cs.control.poses.size(), 1U); // only the good one got through
}

TEST(SlamServerControl, SetPoseNeedsTheLocalizationMode) {
  ControlledServer cs;
  cs.server.server.updateMode(mslam::SlamMode::Mapping);
  sensors::SetPoseReply reply;
  EXPECT_EQ(cs.setPose(poseRequest(), &reply).error_code(),
            grpc::StatusCode::FAILED_PRECONDITION);
  EXPECT_EQ(reply.request_id(), 0U);
  EXPECT_TRUE(cs.control.poses.empty());
  cs.server.server.updateMode(mslam::SlamMode::Localization);
  EXPECT_TRUE(cs.setPose(poseRequest(), &reply).ok());
  EXPECT_EQ(cs.control.poses.size(), 1U);
}

TEST(SlamServerControl, SetModeErrorCodes) {
  ControlledServer cs;
  EXPECT_TRUE(cs.setMode(sensors::SLAM_MODE_MAPPING).ok());
  EXPECT_TRUE(cs.setMode(sensors::SLAM_MODE_LOCALIZATION).ok());
  ASSERT_EQ(cs.control.modes.size(), 2U);
  EXPECT_EQ(cs.control.modes[0], mslam::SlamMode::Mapping);
  EXPECT_EQ(cs.control.modes[1], mslam::SlamMode::Localization);

  // A mode this server does not know (a newer client).
  EXPECT_EQ(cs.setMode(static_cast<sensors::SlamMode>(7)).error_code(),
            grpc::StatusCode::INVALID_ARGUMENT);
  EXPECT_EQ(cs.control.modes.size(), 2U);

  // IMU or LiDAR off in the configuration: it can never succeed.
  cs.control.unavailable = "no IMU";
  sensors::SetModeReply reply;
  const auto status = cs.setMode(sensors::SLAM_MODE_MAPPING, &reply);
  EXPECT_EQ(status.error_code(), grpc::StatusCode::FAILED_PRECONDITION);
  EXPECT_NE(status.error_message().find("no IMU"), std::string::npos);
  EXPECT_EQ(reply.request_id(), 0U);
  EXPECT_EQ(cs.control.modes.size(), 2U);
  // The invalid mode is reported before the configuration's refusal.
  EXPECT_EQ(cs.setMode(static_cast<sensors::SlamMode>(7)).error_code(),
            grpc::StatusCode::INVALID_ARGUMENT);

  // SetMode is not conditioned on the server's current mode.
  cs.control.unavailable.reset();
  cs.server.server.updateMode(mslam::SlamMode::Mapping);
  EXPECT_TRUE(cs.setMode(sensors::SLAM_MODE_LOCALIZATION).ok());
}

TEST(SlamServerControl, RequestIdsIncreaseAndTheHintIsForwarded) {
  ControlledServer cs;
  sensors::SetPoseReply pose_reply;
  sensors::SetModeReply mode_reply;
  ASSERT_TRUE(cs.setPose(poseRequest(), &pose_reply).ok());
  ASSERT_TRUE(cs.setMode(sensors::SLAM_MODE_MAPPING, &mode_reply).ok());
  const auto first = pose_reply.request_id();
  const auto second = mode_reply.request_id();
  ASSERT_TRUE(cs.setPose(poseRequest(), &pose_reply).ok());
  EXPECT_GE(first, 1U);
  EXPECT_GT(second, first);
  EXPECT_GT(pose_reply.request_id(), second);

  ASSERT_EQ(cs.control.poses.size(), 2U);
  const auto &hint = cs.control.poses[0];
  EXPECT_EQ(hint.pose.x, 1.5);
  EXPECT_EQ(hint.pose.y, -2.0);
  EXPECT_EQ(hint.pose.z, 0.25);
  EXPECT_EQ(hint.pose.heading, 0.5);
  EXPECT_EQ(hint.position_sigma, 0.3);
  EXPECT_EQ(hint.heading_sigma, 0.2);
  EXPECT_TRUE(cs.control.has_z[0]);

  // Without z the control is told, so it takes the current z when it applies.
  auto no_z = poseRequest();
  no_z.clear_z();
  ASSERT_TRUE(cs.setPose(no_z).ok());
  EXPECT_FALSE(cs.control.has_z[2]);
}

mslam::LocalizationStatus sampleStatus() {
  mslam::LocalizationStatus status;
  status.mode = mslam::SlamMode::Localization;
  status.state = mslam::LocalizationState::Lost;
  status.episode_request_id = 4;
  status.last_request = {5, mslam::RequestKind::SetMode,
                         mslam::RequestResult::Refused, "still seeding"};
  status.recent_requests = {
      {3, mslam::RequestKind::SetPose, mslam::RequestResult::Superseded, "x"},
      status.last_request};
  status.has_alignment = true;
  status.alignment_reason = mslam::AlignmentReason::HighRms;
  status.alignment_matched_fraction = 0.9;
  status.alignment_rms_m = 0.03;
  status.alignment_uniqueness = 1.5;
  status.translation_information = 0.2;
  status.rotation_information = 0.7;
  status.has_tracking_fit = true;
  status.tracking_matched_fraction = 0.6;
  status.tracking_rms_m = 0.04;
  status.map_points = 1000;
  status.map_voxels = 800;
  status.attempts = 2;
  status.lost_scans = 7;
  status.lost_runs = 2;
  status.longest_lost_run = 5;
  return status;
}

TEST(SlamServerControl, TheStatusCarriesWhatThePipelinePublished) {
  ControlledServer cs;
  cs.server.server.updateLocalizationStatus(sampleStatus());
  const auto status = cs.status();
  ASSERT_TRUE(status.has_localization());
  const auto &l = status.localization();
  EXPECT_EQ(status.mode(), sensors::SLAM_MODE_LOCALIZATION);
  EXPECT_EQ(l.state(), sensors::LOCALIZATION_STATE_LOST);
  EXPECT_EQ(l.episode_request_id(), 4U);
  EXPECT_EQ(l.last_request().request_id(), 5U);
  EXPECT_EQ(l.last_request().kind(), sensors::REQUEST_KIND_SET_MODE);
  EXPECT_EQ(l.last_request().result(), sensors::REQUEST_RESULT_REFUSED);
  EXPECT_EQ(l.last_request().reason(), "still seeding");
  ASSERT_EQ(l.recent_requests_size(), 2);
  EXPECT_EQ(l.recent_requests(0).request_id(), 3U);
  EXPECT_EQ(l.recent_requests(0).result(), sensors::REQUEST_RESULT_SUPERSEDED);
  EXPECT_EQ(l.alignment_reason(), sensors::ALIGNMENT_REASON_HIGH_RMS);
  EXPECT_EQ(l.alignment_matched_fraction(), 0.9);
  EXPECT_EQ(l.alignment_rms_m(), 0.03);
  EXPECT_EQ(l.alignment_uniqueness(), 1.5);
  EXPECT_EQ(l.alignment_translation_information(), 0.2);
  EXPECT_EQ(l.alignment_rotation_information(), 0.7);
  EXPECT_TRUE(l.has_tracking_fit());
  EXPECT_EQ(l.tracking_matched_fraction(), 0.6);
  EXPECT_EQ(l.tracking_rms_m(), 0.04);
  EXPECT_EQ(l.map_points(), 1000U);
  EXPECT_EQ(l.map_voxels(), 800U);
  EXPECT_EQ(l.attempts(), 2U);
  EXPECT_EQ(l.lost_scans(), 7U);
  EXPECT_EQ(l.lost_runs(), 2U);
  EXPECT_EQ(l.longest_lost_run(), 5U);

  // A status that has not seen a window or a request says so, and in mapping
  // the state is UNKNOWN whatever the pipeline's default.
  mslam::LocalizationStatus mapping;
  mapping.mode = mslam::SlamMode::Mapping;
  cs.server.server.updateMode(mslam::SlamMode::Mapping);
  cs.server.server.updateLocalizationStatus(mapping);
  const auto after = cs.status().localization();
  EXPECT_EQ(after.state(), sensors::LOCALIZATION_STATE_UNKNOWN);
  EXPECT_EQ(after.alignment_reason(), sensors::ALIGNMENT_REASON_NONE);
  EXPECT_EQ(after.last_request().request_id(), 0U);
  EXPECT_EQ(after.last_request().result(), sensors::REQUEST_RESULT_NONE);
  EXPECT_FALSE(after.has_tracking_fit());
  EXPECT_EQ(after.recent_requests_size(), 0);
}

TEST(SlamServerControl, AnOldStyleStatusIsUnknownAndMapping) {
  RunningServer rs; // no pipeline ever published a localization status
  grpc::ClientContext context;
  context.set_deadline(std::chrono::system_clock::now() + 5s);
  sensors::SlamStatus status;
  ASSERT_TRUE(rs.stub->GetStatus(&context, sensors::Empty{}, &status).ok());
  EXPECT_EQ(status.mode(), sensors::SLAM_MODE_MAPPING);
  EXPECT_FALSE(status.has_localization());
  EXPECT_EQ(status.localization().state(), sensors::LOCALIZATION_STATE_UNKNOWN);
  EXPECT_EQ(status.localization().last_request().request_id(), 0U);
}

TEST(SlamServerControl, AMappingStatusIsServedAsMappingWithAnUnknownState) {
  RunningServer rs;
  // What a mapping start publishes at construction (SlamPipeline): the client
  // then shows its mode and pose controls without waiting for a request.
  mslam::LocalizationStatus mapping;
  mapping.mode = mslam::SlamMode::Mapping;
  rs.server.updateMode(mslam::SlamMode::Mapping);
  rs.server.updateLocalizationStatus(mapping);
  grpc::ClientContext context;
  context.set_deadline(std::chrono::system_clock::now() + 5s);
  sensors::SlamStatus status;
  ASSERT_TRUE(rs.stub->GetStatus(&context, sensors::Empty{}, &status).ok());
  EXPECT_EQ(status.mode(), sensors::SLAM_MODE_MAPPING);
  ASSERT_TRUE(status.has_localization());
  EXPECT_EQ(status.localization().state(), sensors::LOCALIZATION_STATE_UNKNOWN);
  EXPECT_EQ(status.localization().last_request().request_id(), 0U);
}

TEST(SlamServerControl, PosesCarryTheStateAndTheMode) {
  RunningServer rs;
  const auto next_pose = [&](const std::function<void()> &publish) {
    grpc::ClientContext context;
    context.set_deadline(std::chrono::system_clock::now() + 10s);
    auto reader = rs.stub->GetPose(&context, sensors::Empty{});
    // The stream sends what was published after it connected: publish until
    // one arrives (the handler polls every 100 ms).
    std::atomic<bool> done{false};
    std::thread publisher([&] {
      while (!done.load()) {
        publish();
        std::this_thread::sleep_for(20ms);
      }
    });
    sensors::Pose3D pose;
    const bool ok = reader->Read(&pose);
    done.store(true);
    publisher.join();
    context.TryCancel();
    reader->Finish();
    EXPECT_TRUE(ok);
    return pose;
  };
  const auto publish_pose = [&] {
    rs.server.updatePose(mslam::Pose3D::Ones());
  };

  // Mapping: UNKNOWN, mapping.
  auto pose = next_pose(publish_pose);
  EXPECT_EQ(pose.mode(), sensors::SLAM_MODE_MAPPING);
  EXPECT_EQ(pose.localization_state(), sensors::LOCALIZATION_STATE_UNKNOWN);
  EXPECT_EQ(pose.x(), 1.0);

  // Localization: the state of the last status.
  rs.server.updateMode(mslam::SlamMode::Localization);
  auto status = sampleStatus();
  rs.server.updateLocalizationStatus(status);
  pose = next_pose(publish_pose);
  EXPECT_EQ(pose.mode(), sensors::SLAM_MODE_LOCALIZATION);
  EXPECT_EQ(pose.localization_state(), sensors::LOCALIZATION_STATE_LOST);

  status.state = mslam::LocalizationState::Tracking;
  rs.server.updateLocalizationStatus(status);
  pose = next_pose(publish_pose);
  EXPECT_EQ(pose.localization_state(), sensors::LOCALIZATION_STATE_TRACKING);

  // Back to mapping: the stale state is not stamped on a mapping pose.
  rs.server.updateMode(mslam::SlamMode::Mapping);
  pose = next_pose(publish_pose);
  EXPECT_EQ(pose.mode(), sensors::SLAM_MODE_MAPPING);
  EXPECT_EQ(pose.localization_state(), sensors::LOCALIZATION_STATE_UNKNOWN);
}

// ---------------------------------------------------------------------------
// StreamKeyframes

using KeyframeMessage = sensors::KeyframeStreamMessage;

Eigen::Affine3d poseAtX(double x, double yaw = 0.0) {
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  pose.linear() =
      Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  pose.translation() = Eigen::Vector3d(x, 0.0, 0.0);
  return pose;
}

// Keyframe `id` has `id + 1` points, so a mix-up is visible in the sizes.
void addKeyframes(mslam::SlamServer &server, std::size_t first,
                  std::size_t count) {
  for (std::size_t id = first; id < first + count; ++id) {
    server.addKeyframe(
        id, poseAtX(static_cast<double>(id)),
        std::make_shared<const mslam::PointCloud>(cloudOf(id + 1)));
  }
}

class KeyframeStream {
public:
  KeyframeStream(RunningServer &s, uint64_t epoch = 0, uint64_t next_id = 0) {
    context.set_deadline(std::chrono::system_clock::now() +
                         std::chrono::seconds(30));
    sensors::KeyframeStreamRequest request;
    request.set_epoch(epoch);
    request.set_next_keyframe_id(next_id);
    reader = s.stub->StreamKeyframes(&context, request);
  }
  ~KeyframeStream() {
    context.TryCancel();
    reader->Finish();
  }

  bool next(KeyframeMessage &message) { return reader->Read(&message); }

  // The epoch announcement every stream starts with.
  uint64_t readEpoch() {
    KeyframeMessage message;
    EXPECT_TRUE(next(message));
    EXPECT_EQ(message.payload_case(), KeyframeMessage::kEpochReset);
    return message.epoch_reset().epoch();
  }

  grpc::ClientContext context;
  std::unique_ptr<grpc::ClientReader<KeyframeMessage>> reader;
};

TEST(SlamServerStreamKeyframes, KeyframesArriveInOrderWithTheirCloudsAndPoses) {
  RunningServer rs;
  addKeyframes(rs.server, 0, 3);
  KeyframeStream stream(rs);
  const uint64_t epoch = stream.readEpoch();
  EXPECT_NE(epoch, 0U);

  for (uint64_t id = 0; id < 3; ++id) {
    KeyframeMessage message;
    ASSERT_TRUE(stream.next(message));
    ASSERT_EQ(message.payload_case(), KeyframeMessage::kAdded);
    const auto &added = message.added();
    EXPECT_EQ(added.epoch(), epoch);
    EXPECT_EQ(added.id(), id);
    EXPECT_EQ(added.cloud().x_size(), static_cast<int>(id + 1));
    EXPECT_DOUBLE_EQ(added.pose().x(), static_cast<double>(id));
    EXPECT_DOUBLE_EQ(added.pose().qw(), 1.0); // identity rotation
    EXPECT_DOUBLE_EQ(added.pose().qz(), 0.0);
  }

  // A keyframe added while the stream is open follows.
  addKeyframes(rs.server, 3, 1);
  KeyframeMessage message;
  ASSERT_TRUE(stream.next(message));
  ASSERT_EQ(message.payload_case(), KeyframeMessage::kAdded);
  EXPECT_EQ(message.added().id(), 3U);
}

TEST(SlamServerStreamKeyframes, APoseUpdateArrivesAsAPoseTableWithoutPoints) {
  RunningServer rs;
  addKeyframes(rs.server, 0, 3);
  KeyframeStream stream(rs);
  stream.readEpoch();
  KeyframeMessage message;
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(stream.next(message));
  }

  const std::vector<Eigen::Affine3d> moved = {
      poseAtX(0.0), poseAtX(1.5, M_PI / 2.0), poseAtX(2.5)};
  rs.server.updateKeyframePoses(9, moved);

  ASSERT_TRUE(stream.next(message));
  ASSERT_EQ(message.payload_case(), KeyframeMessage::kPoses);
  const auto &poses = message.poses();
  EXPECT_EQ(poses.graph_version(), 9U);
  ASSERT_EQ(poses.poses_size(), 3);
  EXPECT_EQ(poses.poses(1).id(), 1U);
  EXPECT_DOUBLE_EQ(poses.poses(1).pose().x(), 1.5);
  // A 90 degree yaw as a unit quaternion: w = z = sqrt(0.5).
  EXPECT_NEAR(poses.poses(1).pose().qw(), std::sqrt(0.5), 1e-12);
  EXPECT_NEAR(poses.poses(1).pose().qz(), std::sqrt(0.5), 1e-12);
}

TEST(SlamServerStreamKeyframes, ASlowClientStillGetsTheLatestPoseTable) {
  RunningServer rs;
  addKeyframes(rs.server, 0, 2);
  // Three tables before the client reads anything: it may skip the first two
  // but must end on the third.
  for (uint64_t version = 1; version <= 3; ++version) {
    rs.server.updateKeyframePoses(
        version,
        std::vector<Eigen::Affine3d>{
            poseAtX(0.0), poseAtX(1.0 + static_cast<double>(version))});
  }
  KeyframeStream stream(rs);
  stream.readEpoch();
  uint64_t last_version = 0;
  KeyframeMessage message;
  int adds = 0;
  while (last_version < 3 && stream.next(message)) {
    if (message.payload_case() == KeyframeMessage::kAdded) {
      ++adds;
    } else if (message.payload_case() == KeyframeMessage::kPoses) {
      last_version = message.poses().graph_version();
      EXPECT_EQ(message.poses().poses_size(), 2);
    }
  }
  EXPECT_EQ(last_version, 3U);
  EXPECT_EQ(adds, 2);
}

TEST(SlamServerStreamKeyframes, AResetAnnouncesANewEpochAtOnce) {
  RunningServer rs;
  addKeyframes(rs.server, 0, 2);
  KeyframeStream stream(rs);
  const uint64_t first_epoch = stream.readEpoch();
  KeyframeMessage message;
  ASSERT_TRUE(stream.next(message));
  ASSERT_TRUE(stream.next(message));

  rs.server.reset();
  ASSERT_TRUE(stream.next(message));
  ASSERT_EQ(message.payload_case(), KeyframeMessage::kEpochReset);
  const uint64_t second_epoch = message.epoch_reset().epoch();
  EXPECT_NE(second_epoch, first_epoch);
  EXPECT_NE(second_epoch, 0U);

  // Ids restart at 0 in the new epoch.
  addKeyframes(rs.server, 0, 1);
  ASSERT_TRUE(stream.next(message));
  ASSERT_EQ(message.payload_case(), KeyframeMessage::kAdded);
  EXPECT_EQ(message.added().epoch(), second_epoch);
  EXPECT_EQ(message.added().id(), 0U);
}

TEST(SlamServerStreamKeyframes, ResetKeyframesStartsANewKeyframeEpochOnly) {
  // The switch from localization to mapping: a new keyframe sequence next to a
  // point map that stays as it is.
  RunningServer rs;
  addKeyframes(rs.server, 0, 2);
  rs.publish(2, 4);
  KeyframeStream keyframes(rs);
  const uint64_t keyframe_epoch = keyframes.readEpoch();
  KeyframeMessage message;
  ASSERT_TRUE(keyframes.next(message));
  ASSERT_TRUE(keyframes.next(message));
  MapStream map(rs);
  Chunk first;
  ASSERT_TRUE(map.next(first));
  const uint64_t map_epoch = first.epoch();
  auto before = map.readUntil(2);
  ASSERT_FALSE(before.empty());
  expectSequence(before, 0, 2, 0, 8);

  rs.server.resetKeyframes();
  ASSERT_TRUE(keyframes.next(message));
  ASSERT_EQ(message.payload_case(), KeyframeMessage::kEpochReset);
  EXPECT_NE(message.epoch_reset().epoch(), keyframe_epoch);
  EXPECT_NE(message.epoch_reset().epoch(), 0U);
  const uint64_t second_epoch = message.epoch_reset().epoch();

  // Ids restart at 0 in the new epoch.
  addKeyframes(rs.server, 0, 1);
  ASSERT_TRUE(keyframes.next(message));
  ASSERT_EQ(message.payload_case(), KeyframeMessage::kAdded);
  EXPECT_EQ(message.added().epoch(), second_epoch);
  EXPECT_EQ(message.added().id(), 0U);

  // The point map is untouched: the same epoch, the history still there, and a
  // new increment follows at the next offset.
  rs.publish(1, 4);
  auto after = map.readUntil(3);
  ASSERT_FALSE(after.empty());
  for (const auto &chunk : after) {
    EXPECT_EQ(chunk.epoch(), map_epoch);
  }
  expectSequence(after, 2, 3, 8, 4);
  MapStream fresh(rs);
  Chunk announce;
  ASSERT_TRUE(fresh.next(announce));
  EXPECT_EQ(announce.epoch(), map_epoch);
  expectSequence(fresh.readUntil(3), 0, 3, 0, 12);
}

TEST(SlamServerStreamKeyframes, ClearingTheMapKeepsTheKeyframeEpoch) {
  // The pipeline re-sends the point map after every optimization with
  // clearMap(); the keyframes must survive it.
  RunningServer rs;
  addKeyframes(rs.server, 0, 1);
  KeyframeStream stream(rs);
  const uint64_t epoch = stream.readEpoch();
  KeyframeMessage message;
  ASSERT_TRUE(stream.next(message));

  rs.server.clearMap();
  addKeyframes(rs.server, 1, 1);
  ASSERT_TRUE(stream.next(message));
  ASSERT_EQ(message.payload_case(), KeyframeMessage::kAdded);
  EXPECT_EQ(message.added().epoch(), epoch);
  EXPECT_EQ(message.added().id(), 1U);
}

TEST(SlamServerStreamKeyframes, ResumeSkipsWhatTheClientAlreadyHas) {
  RunningServer rs;
  addKeyframes(rs.server, 0, 5);
  uint64_t epoch = 0;
  {
    KeyframeStream first(rs);
    epoch = first.readEpoch();
  }

  KeyframeStream resumed(rs, epoch, 3);
  EXPECT_EQ(resumed.readEpoch(), epoch);
  KeyframeMessage message;
  for (uint64_t id = 3; id < 5; ++id) {
    ASSERT_TRUE(resumed.next(message));
    ASSERT_EQ(message.payload_case(), KeyframeMessage::kAdded);
    EXPECT_EQ(message.added().id(), id);
  }
  addKeyframes(rs.server, 5, 1);
  ASSERT_TRUE(resumed.next(message));
  ASSERT_EQ(message.payload_case(), KeyframeMessage::kAdded);
  EXPECT_EQ(message.added().id(), 5U); // nothing was repeated in between
}

TEST(SlamServerStreamKeyframes, ResumeAfterAnOptimizationGetsTheCurrentPoses) {
  RunningServer rs;
  addKeyframes(rs.server, 0, 3);
  rs.server.updateKeyframePoses(
      4, std::vector<Eigen::Affine3d>{poseAtX(0), poseAtX(1.1), poseAtX(2.2)});
  uint64_t epoch = 0;
  {
    KeyframeStream first(rs);
    epoch = first.readEpoch();
  }
  KeyframeStream resumed(rs, epoch, 3); // has all three keyframes
  resumed.readEpoch();
  KeyframeMessage message;
  ASSERT_TRUE(resumed.next(message));
  ASSERT_EQ(message.payload_case(), KeyframeMessage::kPoses);
  EXPECT_EQ(message.poses().graph_version(), 4U);
  EXPECT_EQ(message.poses().poses_size(), 3);
}

TEST(SlamServerStreamKeyframes, AStaleEpochRestartsFromTheFirstKeyframe) {
  RunningServer rs;
  addKeyframes(rs.server, 0, 3);
  KeyframeStream stream(rs, /*epoch=*/12345, /*next_id=*/2);
  const uint64_t epoch = stream.readEpoch();
  EXPECT_NE(epoch, 12345U);
  KeyframeMessage message;
  ASSERT_TRUE(stream.next(message));
  ASSERT_EQ(message.payload_case(), KeyframeMessage::kAdded);
  EXPECT_EQ(message.added().id(), 0U);
}

TEST(SlamServerStreamKeyframes, AnOutOfSequenceKeyframeIsIgnored) {
  RunningServer rs;
  addKeyframes(rs.server, 0, 1);
  addKeyframes(rs.server, 5, 1); // would leave a gap
  KeyframeStream stream(rs);
  stream.readEpoch();
  KeyframeMessage message;
  ASSERT_TRUE(stream.next(message));
  EXPECT_EQ(message.added().id(), 0U);
  addKeyframes(rs.server, 1, 1);
  ASSERT_TRUE(stream.next(message));
  EXPECT_EQ(message.added().id(), 1U);
}

// ---------------------------------------------------------------------------
// The latest-value streams and the slices of the map history.

// One GetMapIncrements or GetTransformedScan client.
class CloudStream {
public:
  using Method = std::unique_ptr<grpc::ClientReader<sensors::PointCloud3>> (
      sensors::SlamService::Stub::*)(grpc::ClientContext *,
                                     const sensors::Empty &);

  CloudStream(RunningServer &s, Method method) {
    context.set_deadline(std::chrono::system_clock::now() +
                         std::chrono::seconds(30));
    reader = (s.stub.get()->*method)(&context, sensors::Empty{});
  }
  ~CloudStream() {
    context.TryCancel();
    reader->Finish();
  }

  // Points of the next message; -1 once the stream has ended.
  int nextSize() {
    sensors::PointCloud3 cloud;
    return reader->Read(&cloud) ? cloud.x_size() : -1;
  }

  grpc::ClientContext context;
  std::unique_ptr<grpc::ClientReader<sensors::PointCloud3>> reader;
};

TEST(SlamServerLatestStreams, ANewClientGetsTheLatestIncrementOnly) {
  RunningServer rs;
  rs.publish(1, 3);
  rs.publish(1, 4);
  CloudStream stream(rs, &sensors::SlamService::Stub::GetMapIncrements);
  EXPECT_EQ(stream.nextSize(), 4);
  rs.publish(1, 5);
  EXPECT_EQ(stream.nextSize(), 5);
}

TEST(SlamServerLatestStreams, ClearingTheMapSendsNoIncrement) {
  RunningServer rs;
  rs.publish(1, 3);
  CloudStream stream(rs, &sensors::SlamService::Stub::GetMapIncrements);
  EXPECT_EQ(stream.nextSize(), 3);
  rs.server.clearMap();
  // Time for the handler to see the emptied slot and pass over it.
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  rs.publish(1, 6);
  EXPECT_EQ(stream.nextSize(), 6);
}

TEST(SlamServerLatestStreams, TheTransformedScanIsStreamed) {
  RunningServer rs;
  rs.server.updateTransformedScan(cloudOf(3));
  rs.server.updateTransformedScan(cloudOf(7));
  CloudStream stream(rs, &sensors::SlamService::Stub::GetTransformedScan);
  EXPECT_EQ(stream.nextSize(), 7);
  rs.server.updateTransformedScan(cloudOf(2));
  EXPECT_EQ(stream.nextSize(), 2);
}

TEST(SlamServerLatestStreams, StopEndsEveryKindOfStream) {
  RunningServer rs;
  rs.publish(1, 3);
  rs.server.updateTransformedScan(cloudOf(3));
  addKeyframes(rs.server, 0, 1);
  CloudStream increments(rs, &sensors::SlamService::Stub::GetMapIncrements);
  CloudStream scans(rs, &sensors::SlamService::Stub::GetTransformedScan);
  KeyframeStream keyframes(rs);
  EXPECT_EQ(increments.nextSize(), 3);
  EXPECT_EQ(scans.nextSize(), 3);
  keyframes.readEpoch();
  KeyframeMessage message;
  ASSERT_TRUE(keyframes.next(message));

  const auto begin = Clock::now();
  std::thread stopper([&] { rs.server.stop(); });
  EXPECT_EQ(increments.nextSize(), -1);
  EXPECT_EQ(scans.nextSize(), -1);
  EXPECT_FALSE(keyframes.next(message));
  stopper.join();
  EXPECT_LT(Clock::now() - begin, std::chrono::seconds(3));
}

TEST(SlamServerStreamMap, ABacklogLongerThanOneSliceArrivesWhole) {
  RunningServer rs;
  const std::size_t n = 3 * mslam::kMaxQueuedPerStream + 5;
  rs.publish(n, 2);
  EXPECT_EQ(rs.server.accumulatedMap().size(), 2 * n);
  MapStream stream(rs);
  expectSequence(stream.readUntil(n), 0, n, 0, 2 * n);
}

TEST(SlamServerStreamMap, TheAccumulatedMapIsOfOneEpochDuringResets) {
  RunningServer rs;
  std::atomic<bool> done{false};
  // Every copy must be a run 0, 1, 2, ...: a prefix of one epoch.
  std::thread reader([&] {
    while (!done.load()) {
      const mslam::PointCloud map = rs.server.accumulatedMap();
      for (std::size_t i = 0; i < map.size(); ++i) {
        ASSERT_EQ(map[i].x, static_cast<float>(i));
      }
    }
  });
  for (int epoch = 0; epoch < 20; ++epoch) {
    rs.server.clearMap();
    rs.next_x = 0;
    rs.publish(2 * mslam::kMaxQueuedPerStream, 1);
  }
  done.store(true);
  reader.join();
}

} // namespace
