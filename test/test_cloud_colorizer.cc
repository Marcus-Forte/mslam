#include "JpegEncode.hh"
#include "mslam/slam/dense/CloudColorizer.hh"
#include "mslam/slam/dense/JpegImage.hh"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using mslam::PointCloud;
using mslam::Rgb;

constexpr std::uint64_t k_ms = 1'000'000;

/// 101 x 81 pixels, the view axis on the centre of pixel (50, 40).
mslam::CameraCalibration makeCamera() {
  mslam::CameraCalibration camera;
  camera.width = 101;
  camera.height = 81;
  camera.fx = 100.0;
  camera.fy = 100.0;
  camera.cx = 50.0;
  camera.cy = 40.0;
  return camera;
}

mslam::RgbImage filled(const Rgb &color, unsigned int width = 101,
                       unsigned int height = 81) {
  return {width, height,
          std::vector<Rgb>(static_cast<std::size_t>(width) * height, color)};
}

/// Red tells the column, green the row: 2 per pixel.
mslam::RgbImage ramp() {
  mslam::RgbImage image = filled({});
  for (unsigned int row = 0; row < image.height; ++row) {
    for (unsigned int column = 0; column < image.width; ++column) {
      image.pixels[row * image.width + column] = {
          static_cast<std::uint8_t>(2 * column),
          static_cast<std::uint8_t>(2 * row), 0};
    }
  }
  return image;
}

msensor::CameraFrame makeFrame(std::uint64_t stamp_ns,
                               const mslam::RgbImage &image) {
  msensor::CameraFrame frame;
  frame.header.timestamp = stamp_ns;
  frame.jpeg = mslam::test::encodeJpeg(image);
  return frame;
}

mslam::Trajectory makeTrajectory(std::vector<mslam::TrajectoryRow> rows) {
  mslam::Trajectory trajectory;
  trajectory.setStamp(mslam::TrajectoryStamp::ScanEnd);
  for (const auto &row : rows) {
    trajectory.add(row);
  }
  return trajectory;
}

/// Identity from 0 to @p end_ms, a row every 50 ms.
mslam::Trajectory standingStill(std::uint64_t end_ms = 3000) {
  std::vector<mslam::TrajectoryRow> rows;
  for (std::uint64_t t = 0; t <= end_ms; t += 50) {
    rows.push_back({.timestamp_ns = t * k_ms});
  }
  return makeTrajectory(std::move(rows));
}

/// The coloured clouds a colorizer hands out.
struct Collected {
  std::vector<PointCloud> clouds;
  std::vector<std::vector<Rgb>> colors;
  mslam::CloudColorizer::Sink sink() {
    return [this](PointCloud &cloud, std::vector<Rgb> &cloud_colors) {
      clouds.push_back(cloud);
      colors.push_back(cloud_colors);
    };
  }
};

/// JPEG changes a value a little.
void expectColor(const Rgb &actual, const Rgb &expected) {
  EXPECT_NEAR(actual.r, expected.r, 1);
  EXPECT_NEAR(actual.g, expected.g, 1);
  EXPECT_NEAR(actual.b, expected.b, 1);
}

/// The colours of @p cloud from ramp(), taken at 100 ms.
Collected colorFromRamp(const mslam::CameraCalibration &camera,
                        const mslam::Trajectory &trajectory,
                        const PointCloud &cloud) {
  Collected collected;
  mslam::CloudColorizer colorizer(camera, trajectory, collected.sink());
  colorizer.addCloud(cloud, 100 * k_ms);
  colorizer.addFrame(makeFrame(100 * k_ms, ramp()));
  colorizer.finish();
  return collected;
}

TEST(JpegImage, DecodesWhatWasEncoded) {
  const auto image = ramp();
  const auto decoded = mslam::decodeJpeg(mslam::test::encodeJpeg(image));
  ASSERT_TRUE(decoded.has_value());
  ASSERT_EQ(decoded->width, 101U);
  ASSERT_EQ(decoded->height, 81U);
  expectColor(decoded->at(0, 0), {0, 0, 0});
  expectColor(decoded->at(100, 0), {200, 0, 0});
  expectColor(decoded->at(30, 80), {60, 160, 0});
}

TEST(JpegImage, RefusesWhatIsNotACompleteJpeg) {
  EXPECT_FALSE(mslam::decodeJpeg({}).has_value());
  const std::vector<std::uint8_t> noise(100, 0x42);
  EXPECT_FALSE(mslam::decodeJpeg(noise).has_value());
  auto cut = mslam::test::encodeJpeg(ramp());
  cut.resize(cut.size() / 2);
  EXPECT_FALSE(mslam::decodeJpeg(cut).has_value());
}

TEST(CloudColorizer, WithoutRotationTheCameraLooksAlongTheLidarsX) {
  // Left (+y) of the LiDAR is left in the image, up (+z) is up.
  const auto collected = colorFromRamp(makeCamera(), standingStill(),
                                       {{2.0F, 0.0F, 0.0F, 1.0F},     // centre
                                        {2.0F, 0.4F, 0.0F, 2.0F},     // 20 left
                                        {2.0F, 0.0F, 0.2F, 3.0F},     // 10 up
                                        {4.0F, -0.4F, -0.4F, 4.0F}}); // twice
                                                                      // as far
  ASSERT_EQ(collected.colors.size(), 1U);
  const auto &colors = collected.colors[0];
  ASSERT_EQ(colors.size(), 4U);
  expectColor(colors[0], {100, 80, 0});
  expectColor(colors[1], {60, 80, 0});
  expectColor(colors[2], {100, 60, 0});
  expectColor(colors[3], {120, 100, 0});
}

TEST(CloudColorizer, LeavesOutWhatTheImageDoesNotShow) {
  const auto collected = colorFromRamp(
      makeCamera(), standingStill(),
      {{-2.0F, 0.0F, 0.0F, 1.0F},   // behind: would mirror to the centre
       {2.0F, 1.004F, 0.0F, 2.0F},  // pixel -0.2: still the first column
       {2.0F, 1.012F, 0.0F, 3.0F},  // pixel -0.6: out
       {2.0F, -1.008F, 0.0F, 4.0F}, // pixel 100.4: the last column
       {2.0F, -1.012F, 0.0F, 5.0F}, // pixel 100.6: out
       {2.0F, 0.0F, 1.0F, 6.0F},    // above
       {0.0F, 0.0F, 0.0F, 7.0F},    // in the camera
       {NAN, 0.0F, 0.0F, 8.0F}});
  ASSERT_EQ(collected.clouds.size(), 1U);
  ASSERT_EQ(collected.clouds[0].size(), 2U);
  EXPECT_EQ(collected.clouds[0][0].intensity, 2.0F);
  EXPECT_EQ(collected.clouds[0][1].intensity, 4.0F);
  expectColor(collected.colors[0][0], {0, 80, 0});
  expectColor(collected.colors[0][1], {200, 80, 0});
}

TEST(CloudColorizer, UsesTheMountingOfTheCamera) {
  auto camera = makeCamera();
  camera.translation = {0.5, 1.0, -0.25};
  camera.rotation = {0.0, 0.0, std::numbers::pi / 2}; // looks along +y
  // 2 m in front of it, 0.2 m to its right (+x) and 0.1 m above it.
  const auto collected =
      colorFromRamp(camera, standingStill(), {{0.7F, 3.0F, -0.15F, 1.0F}});
  ASSERT_EQ(collected.colors.size(), 1U);
  expectColor(collected.colors[0][0], {120, 70, 0});
}

TEST(CloudColorizer, TakesThePoseOfTheTrajectoryAtTheTimeOfTheImage) {
  // Moves 1 m to the left from 50 to 150 ms. The point stays in the map.
  const auto trajectory =
      makeTrajectory({{.timestamp_ns = 50 * k_ms, .x = 1.0},
                      {.timestamp_ns = 150 * k_ms, .x = 1.0, .y = 1.0}});
  const PointCloud cloud = {{3.0F, 0.5F, 0.0F, 1.0F}};
  // Half way at the frame's stamp of 100 ms: straight ahead.
  auto camera = makeCamera();
  expectColor(colorFromRamp(camera, trajectory, cloud).colors.at(0).at(0),
              {100, 80, 0});
  // The image shows 20 ms later: 0.2 m further left, 10 pixels.
  camera.time_offset_ms = 20.0;
  expectColor(colorFromRamp(camera, trajectory, cloud).colors.at(0).at(0),
              {120, 80, 0});
}

TEST(CloudColorizer, TakesTheNearestFrameInWhateverOrderTheyCome) {
  const auto trajectory = standingStill();
  const PointCloud cloud = {{2.0F, 0.0F, 0.0F, 1.0F}};
  const Rgb red{200, 0, 0};
  const Rgb green{0, 200, 0};
  Collected collected;
  mslam::CloudColorizer colorizer(makeCamera(), trajectory, collected.sink());
  colorizer.addFrame(makeFrame(100 * k_ms, filled(red)));
  colorizer.addCloud(cloud, 90 * k_ms); // a newer frame is there: at once
  EXPECT_EQ(collected.colors.size(), 1U);
  colorizer.addCloud(cloud, 140 * k_ms);
  colorizer.addCloud(cloud, 160 * k_ms);
  EXPECT_EQ(collected.colors.size(), 1U); // these wait for the next frame
  colorizer.addFrame(makeFrame(200 * k_ms, filled(green)));
  ASSERT_EQ(collected.colors.size(), 3U);
  expectColor(collected.colors[0][0], red);
  expectColor(collected.colors[1][0], red);
  expectColor(collected.colors[2][0], green);
  EXPECT_EQ(colorizer.stats().frames_used, 2U);
}

TEST(CloudColorizer, ACloudWithoutAFrameNearIsLeftOut) {
  const auto trajectory = standingStill();
  const PointCloud cloud = {{2.0F, 0.0F, 0.0F, 1.0F}};
  Collected collected;
  mslam::CloudColorizer colorizer(makeCamera(), trajectory, collected.sink());
  colorizer.addFrame(makeFrame(500 * k_ms, filled({200, 0, 0})));
  colorizer.addCloud(cloud, 399 * k_ms); // 101 ms before
  colorizer.addCloud(cloud, 400 * k_ms); // 100 ms
  colorizer.addCloud(cloud, 600 * k_ms); // 100 ms after
  colorizer.addCloud(cloud, 601 * k_ms);
  EXPECT_EQ(collected.clouds.size(), 1U);
  // The camera has stopped: the clouds do not pile up until the end.
  colorizer.addCloud(cloud, 1602 * k_ms);
  EXPECT_EQ(collected.clouds.size(), 2U);
  colorizer.finish();
  EXPECT_EQ(collected.clouds.size(), 2U);
  const auto &stats = colorizer.stats();
  EXPECT_EQ(stats.clouds, 5U);
  EXPECT_EQ(stats.clouds_without_frame, 3U);
  EXPECT_EQ(stats.points, 5U);
  EXPECT_EQ(stats.points_colored, 2U);
}

TEST(CloudColorizer, CountsTheFramesItCannotUse) {
  const auto trajectory = standingStill(1000);
  const PointCloud cloud = {{2.0F, 0.0F, 0.0F, 1.0F}};
  Collected collected;
  mslam::CloudColorizer colorizer(makeCamera(), trajectory, collected.sink());
  auto cut = makeFrame(500 * k_ms, ramp());
  cut.jpeg.resize(cut.jpeg.size() / 2);
  colorizer.addFrame(std::move(cut));
  colorizer.addCloud(cloud, 500 * k_ms);
  colorizer.addFrame(makeFrame(1010 * k_ms, ramp())); // after the last pose
  colorizer.addCloud(cloud, 1000 * k_ms);
  colorizer.finish();
  EXPECT_TRUE(collected.clouds.empty());
  EXPECT_EQ(colorizer.stats().frames, 2U);
  EXPECT_EQ(colorizer.stats().frames_used, 0U);
  EXPECT_EQ(colorizer.stats().frames_unreadable, 1U);
  EXPECT_EQ(colorizer.stats().frames_without_pose, 1U);
  EXPECT_EQ(colorizer.stats().clouds_without_frame, 2U);
}

TEST(CloudColorizer, RefusesImagesOfAnotherSizeThanTheCalibration) {
  const auto trajectory = standingStill();
  mslam::CloudColorizer colorizer(makeCamera(), trajectory, Collected().sink());
  try {
    colorizer.addFrame(makeFrame(0, filled({}, 64, 48)));
    FAIL();
  } catch (const std::runtime_error &error) {
    const std::string message = error.what();
    EXPECT_NE(message.find("101x81"), std::string::npos) << message;
    EXPECT_NE(message.find("64x48"), std::string::npos) << message;
  }
}

TEST(CloudColorizer, RefusesATrajectoryStampedAtTheScanStart) {
  const mslam::Trajectory csv; // ScanStart
  EXPECT_THROW(mslam::CloudColorizer(makeCamera(), csv, Collected().sink()),
               std::invalid_argument);
}

} // namespace
