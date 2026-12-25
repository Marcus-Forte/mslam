// Which camera frame becomes the image of each keyframe.
#include "mslam/slam/KeyframeImages.hh"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <vector>

namespace {

using Images = mslam::KeyframeImages;

constexpr std::int64_t kBase = 1'000'000'000'000;
constexpr std::int64_t kMs = 1'000'000;
constexpr double kNoGyro = std::numeric_limits<double>::infinity();

// Scan i: [100 i, 100 i + 90] ms, so there is a gap of 10 ms before the next.
Images::ScanWindow scan(int i, std::optional<std::size_t> keyframe,
                        double turn_rate = 0.0) {
  const std::int64_t start_ms = std::int64_t{i} * 100;
  return {.start_ns = kBase + start_ms * kMs,
          .end_ns = kBase + (start_ms + 90) * kMs,
          .keyframe = keyframe,
          .turn_rate = turn_rate};
}

std::shared_ptr<const msensor::CameraFrame> frame(std::int64_t ms) {
  auto out = std::make_shared<msensor::CameraFrame>();
  out->header.timestamp = static_cast<std::uint64_t>(kBase + ms * kMs);
  out->jpeg = {static_cast<std::uint8_t>(ms)};
  return out;
}

// The offset of the image's stamp (ms), -1 without an image.
std::int64_t imageMs(const Images &images, std::size_t keyframe) {
  const auto image = images.image(keyframe);
  return image ? (static_cast<std::int64_t>(image->header.timestamp) - kBase) /
                     kMs
               : -1;
}

TEST(KeyframeImages, HoldsTheFrameOfTheSlowestTurnThenTheEarliest) {
  Images images;
  images.addScan(scan(0, 0, 0.5));
  images.addScan(scan(1, 0, 0.1));
  images.addScan(scan(2, 0, 0.1));
  images.addScan(scan(3, 1, 0.3));
  const auto loser = frame(10);
  for (const auto &f :
       {loser, frame(250), frame(150), frame(160), frame(350)}) {
    images.addFrame(f);
  }
  EXPECT_EQ(imageMs(images, 0), 150);
  EXPECT_EQ(imageMs(images, 1), 350);
  EXPECT_EQ(imageMs(images, 2), -1);
  EXPECT_EQ(loser.use_count(), 1); // released
  EXPECT_EQ(images.counts().frames, 5U);
  EXPECT_EQ(images.counts().inside, 5U);
  EXPECT_EQ(images.counts().outside, 0U);
}

TEST(KeyframeImages, FirstAndLastPointBelongToTheScan) {
  Images images;
  images.addScan(scan(0, 0));
  images.addScan(scan(1, 1));
  images.addFrame(frame(90));
  images.addFrame(frame(100));
  EXPECT_EQ(imageMs(images, 0), 90);
  EXPECT_EQ(imageMs(images, 1), 100);
}

TEST(KeyframeImages, AFrameInAGapIsNotUsed) {
  Images images;
  images.addScan(scan(0, 0));
  images.addFrame(frame(95)); // waits for the next scan, which starts later
  images.addScan(scan(1, 1));
  images.addScan(scan(5, 2)); // after a long stop
  images.addFrame(frame(300));
  EXPECT_EQ(imageMs(images, 1), -1);
  EXPECT_EQ(imageMs(images, 2), -1);
  EXPECT_EQ(images.counts().frames, 2U);
  EXPECT_EQ(images.counts().inside, 0U);
  EXPECT_EQ(images.counts().outside, 0U);
}

TEST(KeyframeImages, AScanWithoutAKeyframeTakesTheFrameAndReleasesIt) {
  Images images;
  const auto f = frame(10);
  images.addFrame(f);
  images.addScan(scan(0, std::nullopt));
  EXPECT_EQ(f.use_count(), 1);
  EXPECT_EQ(images.counts().inside, 1U);
  EXPECT_EQ(images.image(0), nullptr);
}

TEST(KeyframeImages, TheOrderOfArrivalDoesNotChangeTheResult) {
  const std::vector<std::int64_t> stamps = {-2000, -20, 10,  30,  95,
                                            120,   180, 210, 290, 5000};
  const auto run = [&stamps](int frames_ahead, bool reversed) {
    Images images;
    std::vector<std::int64_t> order = stamps;
    if (reversed) {
      std::ranges::reverse(order);
    }
    const auto add_frames = [&images, &order] {
      for (const auto ms : order) {
        images.addFrame(frame(ms));
      }
    };
    for (int i = 0; i < 3; ++i) {
      if (i == frames_ahead) {
        add_frames();
      }
      images.addScan(scan(i, static_cast<std::size_t>(i), i == 1 ? 0.2 : 0.1));
    }
    if (frames_ahead == 3) {
      add_frames();
    }
    return std::vector<std::int64_t>{
        imageMs(images, 0), imageMs(images, 1), imageMs(images, 2),
        static_cast<std::int64_t>(images.counts().inside),
        static_cast<std::int64_t>(images.counts().outside)};
  };
  const std::vector<std::int64_t> expected = {10, 120, 210, 6, 2};
  for (int ahead = 0; ahead <= 3; ++ahead) {
    EXPECT_EQ(run(ahead, false), expected) << ahead;
    EXPECT_EQ(run(ahead, true), expected) << ahead;
  }
}

TEST(KeyframeImages, WithoutAGyroSampleTheEarliestFrameIsHeld) {
  Images images;
  images.addScan(scan(0, 0, kNoGyro));
  images.addScan(scan(1, 0, kNoGyro));
  images.addFrame(frame(120));
  images.addFrame(frame(20));
  EXPECT_EQ(imageMs(images, 0), 20);
  images.addScan(scan(2, 0, 2.0)); // any measured rate is better
  images.addFrame(frame(220));
  EXPECT_EQ(imageMs(images, 0), 220);
}

TEST(KeyframeImages, FramesOfAnotherClockAreCountedOutside) {
  Images images;
  for (int i = 0; i < 100; ++i) { // more than can wait
    images.addFrame(frame(1'000'000 + i));
  }
  images.addScan(scan(0, 0));
  images.addFrame(frame(-500'000));
  EXPECT_EQ(images.counts().frames, 101U);
  EXPECT_EQ(images.counts().inside, 0U);
  EXPECT_EQ(images.counts().outside, 101U);
  EXPECT_EQ(images.image(0), nullptr);
}

TEST(KeyframeImages, TheMarginIsOneSecond) {
  Images images;
  images.addScan(scan(0, 0));
  images.addFrame(frame(-1000));
  images.addFrame(frame(1090));
  EXPECT_EQ(images.counts().outside, 0U);
  images.addFrame(frame(-1001));
  images.addFrame(frame(1091));
  EXPECT_EQ(images.counts().outside, 2U);
}

TEST(KeyframeImages, TheOldestWaitingFrameGoesFirst) {
  Images images;
  const auto oldest = frame(1);
  const auto second = frame(2);
  images.addFrame(second);
  images.addFrame(oldest);
  for (std::size_t i = 0; i + 1 < Images::kMaxWaiting; ++i) {
    images.addFrame(frame(3 + static_cast<std::int64_t>(i)));
  }
  EXPECT_EQ(oldest.use_count(), 1);
  EXPECT_EQ(second.use_count(), 2);
}

TEST(KeyframeImages, ClearForgetsEverything) {
  Images images;
  images.addScan(scan(0, 0));
  images.addFrame(frame(10));
  const auto waiting = frame(500);
  images.addFrame(waiting);
  images.clear();
  EXPECT_EQ(images.image(0), nullptr);
  EXPECT_EQ(images.counts().frames, 0U);
  EXPECT_EQ(waiting.use_count(), 1);
  images.addFrame(frame(10)); // the old scan is gone: it waits
  images.addScan(scan(5, 0));
  EXPECT_EQ(imageMs(images, 0), -1);
}

} // namespace
