#include "JpegEncode.hh"
#include "mslam/slam/dense/CloudColorizer.hh"
#include "mslam/slam/dense/JpegImage.hh"

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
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

struct Colored {
  std::vector<Rgb> colors;
  mslam::CloudColorizer::Stats stats;
};

Colored colorize(const mslam::CameraCalibration &camera,
                 const mslam::Trajectory &trajectory, const PointCloud &cloud,
                 const std::vector<msensor::CameraFrame> &frames,
                 float point_spacing = 0.0F, unsigned int num_threads = 1) {
  std::vector<std::uint64_t> stamps;
  for (const auto &frame : frames) {
    stamps.push_back(frame.header.timestamp);
  }
  mslam::CloudColorizer colorizer(camera, trajectory, cloud, point_spacing,
                                  stamps, num_threads);
  for (const auto &frame : frames) {
    colorizer.addFrame(frame);
  }
  const auto colors = colorizer.colors();
  return {{colors.begin(), colors.end()}, colorizer.stats()};
}

/// A wall across the view at @p x, from y0 to y1 and 0.6 m high.
void addWall(PointCloud &cloud, float x, float y0, float y1,
             float spacing = 0.02F) {
  for (float y = y0; y <= y1; y += spacing) {
    for (float z = -0.3F; z <= 0.3F; z += spacing) {
      cloud.push_back({x, y, z, 1.0F});
    }
  }
}

/// JPEG changes a value a little.
void expectColor(const Rgb &actual, const Rgb &expected) {
  EXPECT_NEAR(actual.r, expected.r, 1);
  EXPECT_NEAR(actual.g, expected.g, 1);
  EXPECT_NEAR(actual.b, expected.b, 1);
}

/// The colours of @p cloud from ramp(), taken at 100 ms.
std::vector<Rgb> colorFromRamp(const mslam::CameraCalibration &camera,
                               const mslam::Trajectory &trajectory,
                               const PointCloud &cloud) {
  return colorize(camera, trajectory, cloud, {makeFrame(100 * k_ms, ramp())})
      .colors;
}

constexpr Rgb k_none = mslam::CloudColorizer::kNoColor;
constexpr Rgb k_red{200, 0, 0};
constexpr Rgb k_green{0, 200, 0};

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
  const auto colors = colorFromRamp(makeCamera(), standingStill(),
                                    {{2.0F, 0.0F, 0.0F, 1.0F},     // centre
                                     {2.0F, 0.4F, 0.0F, 2.0F},     // 20 left
                                     {2.0F, 0.0F, 0.2F, 3.0F},     // 10 up
                                     {4.0F, -0.4F, -0.4F, 4.0F}}); // twice as
                                                                   // far
  ASSERT_EQ(colors.size(), 4U);
  expectColor(colors[0], {100, 80, 0});
  expectColor(colors[1], {60, 80, 0});
  expectColor(colors[2], {100, 60, 0});
  expectColor(colors[3], {120, 100, 0});
}

TEST(CloudColorizer, APointOutsideTheImageHasNoColor) {
  const auto colors = colorFromRamp(
      makeCamera(), standingStill(),
      {{-2.0F, 0.0F, 0.0F, 1.0F},   // behind: would mirror to the centre
       {2.0F, 1.004F, 0.0F, 2.0F},  // pixel -0.2: still the first column
       {2.0F, 1.052F, 0.0F, 3.0F},  // pixel -2.6: out
       {2.0F, -1.008F, 0.0F, 4.0F}, // pixel 100.4: the last column
       {2.0F, -1.052F, 0.0F, 5.0F}, // pixel 102.6: out
       {2.0F, 0.0F, 1.0F, 6.0F},    // above
       {0.0F, 0.0F, 0.0F, 7.0F},    // in the camera
       {NAN, 0.0F, 0.0F, 8.0F}});
  ASSERT_EQ(colors.size(), 8U);
  expectColor(colors[1], {0, 80, 0});
  expectColor(colors[3], {200, 80, 0});
  for (const std::size_t outside : {0, 2, 4, 5, 6, 7}) {
    EXPECT_EQ(colors[outside], k_none) << outside;
  }
}

TEST(CloudColorizer, UsesTheMountingOfTheCamera) {
  auto camera = makeCamera();
  camera.translation = {0.5, 1.0, -0.25};
  camera.rotation = {0.0, 0.0, std::numbers::pi / 2}; // looks along +y
  // 2 m in front of it, 0.2 m to its right (+x) and 0.1 m above it.
  expectColor(
      colorFromRamp(camera, standingStill(), {{0.7F, 3.0F, -0.15F, 1.0F}})[0],
      {120, 70, 0});
}

TEST(CloudColorizer, TakesThePoseOfTheTrajectoryAtTheTimeOfTheImage) {
  // Moves 1 m to the left from 50 to 150 ms. The point stays in the map.
  const auto trajectory =
      makeTrajectory({{.timestamp_ns = 50 * k_ms, .x = 1.0},
                      {.timestamp_ns = 150 * k_ms, .x = 1.0, .y = 1.0}});
  const PointCloud cloud = {{3.0F, 0.5F, 0.0F, 1.0F}};
  // Half way at the frame's stamp of 100 ms: straight ahead.
  auto camera = makeCamera();
  expectColor(colorFromRamp(camera, trajectory, cloud)[0], {100, 80, 0});
  // The image shows 20 ms later: 0.2 m further left, 10 pixels.
  camera.time_offset_ms = 20.0;
  expectColor(colorFromRamp(camera, trajectory, cloud)[0], {120, 80, 0});
}

TEST(CloudColorizer, APointBehindASurfaceHasNoColor) {
  PointCloud cloud = {{4.0F, 0.0F, 0.0F, 1.0F},   // behind the wall
                      {4.0F, 1.2F, 0.0F, 1.0F},   // beside it
                      {2.05F, 0.0F, 0.0F, 1.0F}}; // the wall is not that thin
  addWall(cloud, 2.0F, -0.3F, 0.3F);
  const auto [colors, stats] = colorize(makeCamera(), standingStill(), cloud,
                                        {makeFrame(100 * k_ms, filled(k_red))});
  EXPECT_EQ(colors[0], k_none);
  for (std::size_t i = 1; i < colors.size(); ++i) {
    expectColor(colors[i], k_red);
  }
  EXPECT_EQ(stats.points, cloud.size());
  EXPECT_EQ(stats.points_colored, cloud.size() - 1);
}

TEST(CloudColorizer, AThinnedSurfaceStillHidesWhatIsBehindIt) {
  // 25 pixels between the points of the wall. The point behind it is in a gap.
  PointCloud cloud = {{4.0F, 0.0F, 0.0F, 1.0F}};
  addWall(cloud, 2.0F, -0.75F, 0.8F, 0.5F);
  const std::vector frames = {makeFrame(100 * k_ms, filled(k_red))};
  const auto color = [&](float point_spacing) {
    return colorize(makeCamera(), standingStill(), cloud, frames, point_spacing)
        .colors[0];
  };
  expectColor(color(0.0F), k_red);
  EXPECT_EQ(color(0.5F), k_none);
}

TEST(CloudColorizer, AFloorDoesNotHideItself) {
  // Seen from 1 m above. Much farther than 3 m it does (DepthImage).
  PointCloud cloud;
  for (float x = 2.6F; x <= 3.0F; x += 0.02F) {
    for (float y = -1.0F; y <= 1.0F; y += 0.02F) {
      cloud.push_back({x, y, -1.0F, 1.0F});
    }
  }
  auto camera = makeCamera(); // as fine as a real one
  camera.width = 1010;
  camera.height = 810;
  camera.fx = camera.fy = 1000.0;
  camera.cx = 505.0;
  camera.cy = 405.0;
  const auto stats = colorize(camera, standingStill(), cloud,
                              {makeFrame(100 * k_ms, filled(k_red, 1010, 810))})
                         .stats;
  EXPECT_EQ(stats.points_colored, cloud.size());
}

TEST(CloudColorizer, AHiddenPointTakesItsColorFromAFrameThatShowsIt) {
  // Steps 1.5 m to the left, out from behind the wall.
  std::vector<mslam::TrajectoryRow> rows;
  for (std::uint64_t t = 0; t <= 1000; t += 50) {
    rows.push_back({.timestamp_ns = t * k_ms, .y = t < 500 ? 0.0 : 1.5});
  }
  PointCloud cloud = {{4.0F, 0.0F, 0.0F, 1.0F}};
  addWall(cloud, 2.0F, -0.3F, 0.3F);
  const auto colors = colorize(makeCamera(), makeTrajectory(rows), cloud,
                               {makeFrame(100 * k_ms, filled(k_red)),
                                makeFrame(900 * k_ms, filled(k_green))})
                          .colors;
  expectColor(colors[0], k_green);
  // The wall was nearer at first.
  expectColor(colors[1], k_red);
}

TEST(CloudColorizer, PrefersTheFrameTakenWhileTurningSlowly) {
  // Turns at 1 rad/s until 500 ms, straight ahead at 250 ms, then stands still.
  std::vector<mslam::TrajectoryRow> rows;
  for (std::uint64_t t = 0; t <= 1000; t += 50) {
    const double yaw = 0.001 * static_cast<double>(t) - 0.25;
    rows.push_back({.timestamp_ns = t * k_ms, .yaw = t < 500 ? yaw : 0.0});
  }
  const auto trajectory = makeTrajectory(rows);
  const PointCloud cloud = {{2.0F, 0.0F, 0.0F, 1.0F}};
  const auto fast = makeFrame(250 * k_ms, filled(k_red));
  const auto slow = makeFrame(800 * k_ms, filled(k_green));
  const auto [colors, stats] =
      colorize(makeCamera(), trajectory, cloud, {fast, slow, fast});
  expectColor(colors[0], k_green);
  EXPECT_EQ(stats.frames, 3U);
  EXPECT_EQ(stats.frames_used, 1U);
  // A blurred one is better than none.
  expectColor(colorize(makeCamera(), trajectory, cloud, {fast}).colors[0],
              k_red);
}

TEST(CloudColorizer, PrefersTheNearerFrame) {
  std::vector<mslam::TrajectoryRow> rows;
  for (std::uint64_t t = 0; t <= 1000; t += 50) {
    rows.push_back({.timestamp_ns = t * k_ms, .x = t < 500 ? 0.0 : 2.0});
  }
  const auto colors =
      colorize(makeCamera(), makeTrajectory(rows), {{4.0F, 0.0F, 0.0F, 1.0F}},
               {makeFrame(100 * k_ms, filled(k_red)),
                makeFrame(900 * k_ms, filled(k_green))})
          .colors;
  expectColor(colors[0], k_green);
}

TEST(CloudColorizer, ThePointsOfAPatchShareAFrameButNotAColor) {
  // 2 cm apart at 1 m: two pixels.
  const auto colors =
      colorFromRamp(makeCamera(), standingStill(),
                    {{1.0F, 0.001F, 0.0F, 1.0F}, {1.0F, 0.021F, 0.0F, 1.0F}});
  expectColor(colors[0], {100, 80, 0});
  expectColor(colors[1], {96, 80, 0});
}

TEST(CloudColorizer, TheNumberOfThreadsDoesNotChangeTheColors) {
  // Enough patches (24 m^2) for the loops to be split.
  PointCloud cloud;
  for (float y = -3.0F; y <= 3.0F; y += 0.025F) {
    for (float z = -2.0F; z <= 2.0F; z += 0.025F) {
      cloud.push_back({3.0F, y, z, 1.0F});
    }
  }
  addWall(cloud, 2.0F, -0.3F, 0.3F);
  std::vector<mslam::TrajectoryRow> rows;
  std::vector<msensor::CameraFrame> frames;
  for (std::uint64_t t = 0; t <= 1000; t += 50) {
    const double left = 0.002 * static_cast<double>(t) - 1.0;
    rows.push_back({.timestamp_ns = t * k_ms, .y = left, .yaw = -0.3 * left});
    frames.push_back(makeFrame(t * k_ms, ramp()));
  }
  const auto trajectory = makeTrajectory(rows);
  const auto one = colorize(makeCamera(), trajectory, cloud, frames, 0.0F, 1);
  EXPECT_GT(one.stats.frames_used, 1U);
  EXPECT_GT(one.stats.points_colored, cloud.size() / 3);
  EXPECT_LT(one.stats.points_colored, cloud.size());
  for (const unsigned int num_threads : {0U, 4U}) {
    const auto many =
        colorize(makeCamera(), trajectory, cloud, frames, 0.0F, num_threads);
    EXPECT_EQ(many.colors, one.colors);
    EXPECT_EQ(many.stats.frames_used, one.stats.frames_used);
  }
}

TEST(CloudColorizer, CountsTheFramesItCannotUse) {
  auto cut = makeFrame(500 * k_ms, ramp());
  cut.jpeg.resize(cut.jpeg.size() / 2);
  const auto [colors, stats] =
      colorize(makeCamera(), standingStill(1000), {{2.0F, 0.0F, 0.0F, 1.0F}},
               {cut, makeFrame(1010 * k_ms, ramp())}); // after the last pose
  EXPECT_EQ(colors[0], k_none);
  EXPECT_EQ(stats.frames, 2U);
  EXPECT_EQ(stats.frames_used, 0U);
  EXPECT_EQ(stats.frames_unreadable, 1U);
  EXPECT_EQ(stats.frames_without_pose, 1U);
  EXPECT_EQ(stats.points_colored, 0U);
}

TEST(CloudColorizer, RefusesImagesOfAnotherSizeThanTheCalibration) {
  try {
    colorize(makeCamera(), standingStill(), {},
             {makeFrame(0, filled({}, 64, 48))});
    FAIL();
  } catch (const std::runtime_error &error) {
    const std::string message = error.what();
    EXPECT_NE(message.find("101x81"), std::string::npos) << message;
    EXPECT_NE(message.find("64x48"), std::string::npos) << message;
  }
}

TEST(CloudColorizer, RefusesMoreFramesThanStamps) {
  const PointCloud cloud;
  mslam::CloudColorizer colorizer(makeCamera(), standingStill(), cloud, 0.0F,
                                  {});
  EXPECT_THROW(colorizer.addFrame(makeFrame(0, ramp())), std::runtime_error);
}

TEST(CloudColorizer, RefusesATrajectoryStampedAtTheScanStart) {
  const mslam::Trajectory csv; // ScanStart
  EXPECT_THROW(colorize(makeCamera(), csv, {}, {}), std::invalid_argument);
}

} // namespace
