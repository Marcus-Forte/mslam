#include "mslam/slam/CameraRelay.hh"

#include "camera.grpc.pb.h"
#include "msensor/bus/topic.hh"
#include "mslam/slam/SlamServer.hh"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <grpcpp/grpcpp.h>
#include <gtest/gtest.h>
#include <memory>
#include <mutex>
#include <spdlog/spdlog.h>
#include <string>
#include <string_view>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Frame = sensors::CameraStreamReply;

std::string socketAddress() {
  static std::atomic<int> counter{0};
  return "unix:/tmp/mslam_camera_test_" + std::to_string(::getpid()) + "_" +
         std::to_string(counter++) + ".sock";
}

// Polls, so that a bug fails the test instead of hanging it.
bool waitFor(const std::function<bool()> &condition) {
  const auto deadline = Clock::now() + 10s;
  while (!condition()) {
    if (Clock::now() > deadline) {
      return false;
    }
    std::this_thread::sleep_for(1ms);
  }
  return true;
}

// The bytes and stamp depend on the sequence number, so a mixed-up or altered
// frame shows. The image starts with a JPEG header that says 640x480.
Frame frameOf(std::uint32_t sequence, std::size_t bytes = 1000) {
  std::string image(bytes, '\0');
  for (std::size_t i = 0; i < bytes; ++i) {
    image[i] = static_cast<char>(i + sequence);
  }
  // SOI, then a SOF0 segment: length, precision, height, width, one component.
  constexpr std::string_view header("\xFF\xD8\xFF\xC0\x00\x0B\x08\x01\xE0"
                                    "\x02\x80\x01\x01\x11\x00",
                                    15);
  image.replace(0, header.size(), header);
  Frame frame;
  frame.mutable_header()->set_sequence_number(sequence);
  frame.mutable_header()->set_timestamp(1'700'000'000'000'000'000ULL +
                                        sequence);
  frame.set_encoding(sensors::MJPEG);
  frame.set_image_data(std::move(image));
  return frame;
}

// The camera of a sensor server: sends what the test gives it.
class FakeSensorServer final : public sensors::CameraService::Service {
public:
  explicit FakeSensorServer(const std::string &address) {
    grpc::ServerBuilder builder;
    builder.AddListeningPort(address, grpc::InsecureServerCredentials());
    builder.RegisterService(this);
    server_ = builder.BuildAndStart();
  }
  ~FakeSensorServer() override {
    stopping_ = true;
    server_->Shutdown(std::chrono::system_clock::now() + 1s);
  }

  void send(const Frame &frame) {
    std::lock_guard lock(mutex_);
    queue_.push_back(frame);
    cv_.notify_all();
  }

  /// Subscriptions so far and open now.
  int calls() const { return calls_; }
  int active() const { return active_; }

  grpc::Status getCameraFrame(grpc::ServerContext *context,
                              const sensors::CameraStreamRequest *,
                              grpc::ServerWriter<Frame> *writer) override {
    ++calls_;
    ++active_;
    while (!stopping_ && !context->IsCancelled()) {
      Frame frame;
      {
        std::unique_lock lock(mutex_);
        if (!cv_.wait_for(lock, 10ms, [this] { return !queue_.empty(); })) {
          continue;
        }
        frame = std::move(queue_.front());
        queue_.pop_front();
      }
      if (!writer->Write(frame)) {
        break;
      }
    }
    --active_;
    return grpc::Status::OK;
  }

private:
  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<Frame> queue_;
  std::atomic<bool> stopping_{false};
  std::atomic<int> calls_{0};
  std::atomic<int> active_{0};
  std::unique_ptr<grpc::Server> server_;
};

// A viewer of the SLAM server's camera stream.
class Viewer {
public:
  explicit Viewer(const std::string &address)
      : stub_(sensors::CameraService::NewStub(
            grpc::CreateChannel(address, grpc::InsecureChannelCredentials()))) {
    context_.set_deadline(std::chrono::system_clock::now() + 20s);
    reader_ = stub_->getCameraFrame(&context_, {});
  }
  ~Viewer() { context_.TryCancel(); }

  bool read(Frame &frame) { return reader_->Read(&frame); }
  grpc::Status finish() { return reader_->Finish(); }

private:
  grpc::ClientContext context_;
  std::unique_ptr<sensors::CameraService::Stub> stub_;
  std::unique_ptr<grpc::ClientReader<Frame>> reader_;
};

// The relay reading a fake sensor server, and the SLAM server serving it. The
// relay's clock only moves when the test says so.
class CameraRelayTest : public ::testing::Test {
protected:
  CameraRelayTest()
      : sensor_address_(socketAddress()), slam_address_(socketAddress()) {}

  void startSensor() {
    sensor_ = std::make_unique<FakeSensorServer>(sensor_address_);
  }

  void startSlam() {
    relay_ = std::make_shared<mslam::CameraRelay>(
        sensor_address_, spdlog::default_logger(), [this] {
          return Clock::time_point(std::chrono::milliseconds(now_ms_.load()));
        });
    relay_->startSampling();
    server_ = std::make_unique<mslam::SlamServer>(spdlog::default_logger(),
                                                  slam_address_, relay_);
    server_->start();
  }

  void start() {
    startSensor();
    startSlam();
    ASSERT_TRUE(waitFor([this] { return sensor_->active() == 1; }));
  }

  void TearDown() override {
    server_.reset();
    relay_.reset();
    sensor_.reset();
    std::remove(sensor_address_.substr(5).c_str());
    std::remove(slam_address_.substr(5).c_str());
  }

  // Sends a frame and waits until the relay has counted it.
  void deliver(const Frame &frame) {
    const auto count = relay_->cameraStatus().frames_received;
    sensor_->send(frame);
    ASSERT_TRUE(waitFor(
        [&] { return relay_->cameraStatus().frames_received == count + 1; }));
  }

  // A viewer only gets the frames that arrive once its call is in the server,
  // which it cannot see: send until it has read one. Returns the last number
  // sent.
  std::uint32_t attach(Viewer &viewer, std::uint32_t first) {
    std::atomic<bool> attached{false};
    std::uint32_t sequence = first;
    std::thread sender([&] {
      while (!attached) {
        sensor_->send(frameOf(sequence++));
        std::this_thread::sleep_for(5ms);
      }
    });
    Frame frame;
    const bool ok = viewer.read(frame);
    attached = true;
    sender.join();
    EXPECT_TRUE(ok);
    return sequence - 1;
  }

  // Reads until the frame `sequence`, skipping older ones.
  static bool readUpTo(Viewer &viewer, std::uint32_t sequence, Frame &frame) {
    while (viewer.read(frame)) {
      if (frame.header().sequence_number() == sequence) {
        return true;
      }
    }
    return false;
  }

  sensors::CameraStatus status() {
    auto stub = sensors::SlamService::NewStub(
        grpc::CreateChannel(slam_address_, grpc::InsecureChannelCredentials()));
    grpc::ClientContext context;
    context.set_deadline(std::chrono::system_clock::now() + 10s);
    sensors::SlamStatus response;
    EXPECT_TRUE(stub->GetStatus(&context, {}, &response).ok());
    EXPECT_TRUE(response.has_camera());
    return response.camera();
  }

  const std::string sensor_address_;
  const std::string slam_address_;
  std::atomic<std::int64_t> now_ms_{1'000'000};
  std::unique_ptr<FakeSensorServer> sensor_;
  std::shared_ptr<mslam::CameraRelay> relay_;
  std::unique_ptr<mslam::SlamServer> server_;
};

TEST_F(CameraRelayTest, FramesArriveThroughTheSlamPortUnchanged) {
  start();
  Viewer viewer(slam_address_);
  const std::uint32_t last = attach(viewer, 1);

  const Frame sent = frameOf(last + 1, 100'000);
  sensor_->send(sent);
  Frame received;
  ASSERT_TRUE(readUpTo(viewer, last + 1, received));
  EXPECT_EQ(received.header().timestamp(), sent.header().timestamp());
  EXPECT_EQ(received.encoding(), sensors::MJPEG);
  EXPECT_EQ(received.image_data(), sent.image_data());
}

TEST_F(CameraRelayTest, TheStatusCountsFramesWithNobodyWatching) {
  start();
  auto camera = status();
  EXPECT_EQ(camera.feed(), sensors::CAMERA_FEED_NO_FRAMES);
  EXPECT_EQ(camera.frame_age_ms(), -1);
  EXPECT_EQ(camera.frames_received(), 0U);
  EXPECT_EQ(camera.rate_hz(), 0.0);

  // 10 Hz, with the number 4 missing.
  for (const std::uint32_t sequence : {1U, 2U, 3U, 5U, 6U}) {
    now_ms_ += 100;
    deliver(frameOf(sequence));
  }
  camera = status();
  EXPECT_EQ(camera.feed(), sensors::CAMERA_FEED_RECEIVING);
  EXPECT_EQ(camera.frame_age_ms(), 0);
  EXPECT_EQ(camera.frames_received(), 5U);
  EXPECT_EQ(camera.frames_lost(), 1U);
  EXPECT_DOUBLE_EQ(camera.rate_hz(), 10.0);
  EXPECT_EQ(camera.width(), 640U);
  EXPECT_EQ(camera.height(), 480U);

  // Overdue: the rate falls before the feed is stale.
  now_ms_ += 1000;
  camera = status();
  EXPECT_EQ(camera.feed(), sensors::CAMERA_FEED_RECEIVING);
  EXPECT_LT(camera.rate_hz(), 4.0);
  EXPECT_GT(camera.rate_hz(), 0.0);

  now_ms_ += 2000;
  camera = status();
  EXPECT_EQ(camera.feed(), sensors::CAMERA_FEED_NO_FRAMES);
  EXPECT_EQ(camera.frame_age_ms(), 3000);
  EXPECT_EQ(camera.rate_hz(), 0.0);
  EXPECT_EQ(camera.frames_received(), 5U);

  // Back: the gap is not part of the rate.
  deliver(frameOf(7));
  now_ms_ += 50;
  deliver(frameOf(8));
  camera = status();
  EXPECT_EQ(camera.feed(), sensors::CAMERA_FEED_RECEIVING);
  EXPECT_DOUBLE_EQ(camera.rate_hz(), 20.0);
}

TEST_F(CameraRelayTest, UnusableFramesAreNeitherCountedNorForwarded) {
  start();
  Viewer viewer(slam_address_);
  const std::uint32_t last = attach(viewer, 1);
  ASSERT_TRUE(
      waitFor([&] { return relay_->cameraStatus().frames_received == last; }));

  Frame raw = frameOf(last + 1);
  raw.set_encoding(sensors::RGB8);
  Frame empty = frameOf(last + 2);
  empty.clear_image_data();
  sensor_->send(raw);
  sensor_->send(empty);
  sensor_->send(frameOf(last + 3));

  Frame received;
  while (viewer.read(received) && received.header().sequence_number() <= last) {
  }
  EXPECT_EQ(received.header().sequence_number(), last + 3);
  EXPECT_EQ(relay_->cameraStatus().frames_received, last + 1);
}

TEST_F(CameraRelayTest, TheSensorServerSeesOneSubscriptionWhateverTheViewers) {
  start();
  std::uint32_t next = 1;
  for (int round = 0; round < 2; ++round) {
    Viewer first(slam_address_);
    Viewer second(slam_address_);
    next = attach(first, next) + 1;
    next = attach(second, next) + 1;
    EXPECT_EQ(sensor_->calls(), 1);
    EXPECT_EQ(sensor_->active(), 1);
  }
  // With everybody gone the frames still come.
  const auto count = relay_->cameraStatus().frames_received;
  sensor_->send(frameOf(next));
  EXPECT_TRUE(
      waitFor([&] { return relay_->cameraStatus().frames_received > count; }));
  EXPECT_EQ(sensor_->calls(), 1);
  EXPECT_EQ(sensor_->active(), 1);
}

TEST_F(CameraRelayTest, AViewerThatDoesNotReadHoldsUpNobody) {
  start();
  Viewer blocked(slam_address_);
  std::uint32_t next = attach(blocked, 1) + 1;
  Viewer reading(slam_address_);
  next = attach(reading, next) + 1;

  // Far more than gRPC's flow-control window holds for the blocked one.
  for (int i = 0; i < 40; ++i, ++next) {
    deliver(frameOf(next, 1 << 20));
    Frame received;
    ASSERT_TRUE(readUpTo(reading, next, received));
  }
}

TEST_F(CameraRelayTest, TheRunsSubscriptionAndAViewerBothGetEveryFrame) {
  start();
  Viewer viewer(slam_address_);
  const std::uint32_t last = attach(viewer, 1);
  ASSERT_TRUE(
      waitFor([&] { return relay_->cameraStatus().frames_received == last; }));
  const auto run = server_->subscribeCamera(64);
  ASSERT_NE(run, nullptr);

  for (std::uint32_t sequence = last + 1; sequence <= last + 5; ++sequence) {
    deliver(frameOf(sequence));
    Frame seen;
    ASSERT_TRUE(readUpTo(viewer, sequence, seen));
    std::shared_ptr<const msensor::CameraFrame> frame;
    ASSERT_TRUE(waitFor([&] {
      frame = run->tryPop();
      // One of the attaching frames may still have been on its way.
      return frame && frame->header.sequence_number > last;
    }));
    EXPECT_EQ(frame->header.sequence_number, sequence);
    EXPECT_EQ(std::string(frame->jpeg.begin(), frame->jpeg.end()),
              frameOf(sequence).image_data());
  }
  EXPECT_EQ(run->dropped(), 0U);
  EXPECT_EQ(status().frames_received(), last + 5);
}

TEST_F(CameraRelayTest, StopIsPromptWithOpenCameraStreams) {
  start();
  Viewer blocked(slam_address_);
  std::uint32_t next = attach(blocked, 1) + 1;
  Viewer idle(slam_address_);
  next = attach(idle, next) + 1;
  for (int i = 0; i < 10; ++i, ++next) {
    deliver(frameOf(next, 1 << 20));
  }
  std::thread reader([&] {
    Frame frame;
    while (idle.read(frame)) {
    }
  });

  const auto begin = Clock::now();
  server_->stop();
  EXPECT_LT(Clock::now() - begin, 3s);
  reader.join();
  server_.reset(); // with the blocked viewer's call still not finished
}

TEST_F(CameraRelayTest, ASensorServerThatStartsLaterIsPickedUp) {
  startSlam();
  EXPECT_EQ(status().feed(), sensors::CAMERA_FEED_NO_FRAMES);
  Viewer viewer(slam_address_);
  std::this_thread::sleep_for(100ms); // let the first attempt fail

  startSensor();
  ASSERT_TRUE(waitFor([this] { return sensor_->active() == 1; }));
  const std::uint32_t last = attach(viewer, 1);
  EXPECT_TRUE(
      waitFor([&] { return relay_->cameraStatus().frames_received == last; }));
}

TEST_F(CameraRelayTest, SamplingCanBeStoppedAndStartedAgain) {
  start();
  deliver(frameOf(1));
  deliver(frameOf(3)); // the number 2 is lost
  relay_->stopSampling();
  EXPECT_FALSE(relay_->isOpened());
  ASSERT_TRUE(waitFor([this] { return sensor_->active() == 0; }));
  relay_->startSampling();
  EXPECT_TRUE(relay_->isOpened());
  ASSERT_TRUE(waitFor([this] { return sensor_->active() == 1; }));
  deliver(frameOf(5)); // a new stream: the jump from 3 is not a loss
  EXPECT_EQ(relay_->cameraStatus().frames_received, 3U);
  EXPECT_EQ(relay_->cameraStatus().frames_lost, 1U);
}

TEST(SlamServerWithoutCamera, TheStreamIsUnavailableAndTheStatusSaysOff) {
  const std::string address = socketAddress();
  mslam::SlamServer server(spdlog::default_logger(), address);
  server.start();
  EXPECT_EQ(server.subscribeCamera(4), nullptr);

  Viewer viewer(address);
  Frame frame;
  EXPECT_FALSE(viewer.read(frame));
  const grpc::Status status = viewer.finish();
  EXPECT_EQ(status.error_code(), grpc::StatusCode::UNAVAILABLE);
  EXPECT_EQ(status.error_message(), "Camera not available");

  auto stub = sensors::SlamService::NewStub(
      grpc::CreateChannel(address, grpc::InsecureChannelCredentials()));
  grpc::ClientContext context;
  sensors::SlamStatus response;
  ASSERT_TRUE(stub->GetStatus(&context, {}, &response).ok());
  EXPECT_EQ(response.camera().feed(), sensors::CAMERA_FEED_OFF);
  EXPECT_EQ(response.camera().frame_age_ms(), -1);

  server.stop();
  std::remove(address.substr(5).c_str());
}

} // namespace
