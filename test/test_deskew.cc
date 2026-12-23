#include "DeskewScan.hh"
#include "mslam/slam/ScanTiming.hh"

#include "mslam/slam/Deskew.hh"
#include "mslam/slam/ImuScanSync.hh"

#include <gtest/gtest.h>
#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

constexpr double kDeltaT = 0.5; // seconds between LiDAR points
constexpr uint64_t kNanoseconds = 1'000'000'000ULL;

mslam::Point makePoint(float x, float y, float z, float intensity = 0.0F) {
  mslam::Point point;
  point.x = x;
  point.y = y;
  point.z = z;
  point.intensity = intensity;
  return point;
}

msensor::IMUData makeImu(uint64_t timestamp_ns, float gx, float gy, float gz) {
  msensor::IMUData data{};
  data.header.timestamp = timestamp_ns;
  data.gx = gx;
  data.gy = gy;
  data.gz = gz;
  return data;
}

mslam::Scan makeScan(uint64_t timestamp_ns, std::size_t num_points) {
  mslam::Scan scan;
  scan.header.timestamp = timestamp_ns;
  scan.points.reserve(num_points);
  for (std::size_t i = 0; i < num_points; ++i) {
    scan.points.push_back(makePoint(1.0F, 0.0F, 0.0F));
  }
  return scan;
}

TEST(DeskewWithImu, ReturnsEmptyResultForEmptyScan) {
  mslam::Scan scan;
  scan.header.timestamp = 0;
  const std::vector<msensor::IMUData> imu;

  const auto result = test::deskew(scan, imu, kDeltaT);

  EXPECT_TRUE(result->points.empty());
  EXPECT_EQ(result->header.timestamp, scan.header.timestamp);
}

TEST(DeskewWithImu, ThrowsForNonPositiveDeltaTime) {
  const auto scan = makeScan(0, 2);
  const std::vector<msensor::IMUData> imu{makeImu(0, 0.0F, 0.0F, 0.0F)};

  EXPECT_THROW(test::deskew(scan, imu, 0.0), std::invalid_argument);
  EXPECT_THROW(test::deskew(scan, imu, -0.1), std::invalid_argument);
  EXPECT_THROW(
      test::deskew(scan, imu, std::numeric_limits<double>::quiet_NaN()),
      std::invalid_argument);
}

TEST(DeskewWithImu, LeavesScanUnchangedWhenNoImuSamplesFit) {
  mslam::Scan scan;
  scan.header.timestamp = 0;
  scan.points.push_back(makePoint(1.0F, 0.0F, 0.0F, 10.0F));
  scan.points.push_back(makePoint(0.0F, 1.0F, 0.0F, 20.0F));

  const std::vector<msensor::IMUData> imu;

  const auto result = test::deskew(scan, imu, kDeltaT);

  ASSERT_EQ(result->points.size(), scan.points.size());
  for (std::size_t i = 0; i < scan.points.size(); ++i) {
    EXPECT_FLOAT_EQ(result->points[i].x, scan.points[i].x);
    EXPECT_FLOAT_EQ(result->points[i].y, scan.points[i].y);
    EXPECT_FLOAT_EQ(result->points[i].z, scan.points[i].z);
    EXPECT_FLOAT_EQ(result->points[i].intensity, scan.points[i].intensity);
  }
}

TEST(DeskewWithImu, IgnoresImuSamplesOutsideScanDuration) {
  const auto scan = makeScan(kNanoseconds, 3); // spans [1e9, 2e9] ns
  const float gz = static_cast<float>(M_PI / 2.0);

  const std::vector<msensor::IMUData> imu{
      // Before the scan window: ignored.
      makeImu(0, 0.0F, 0.0F, static_cast<float>(M_PI)),
      // Inside the scan window.
      makeImu(kNanoseconds, 0.0F, 0.0F, gz),
      makeImu(2 * kNanoseconds, 0.0F, 0.0F, gz),
      // After the scan window: ignored.
      makeImu(3 * kNanoseconds, 0.0F, 0.0F, static_cast<float>(M_PI))};

  const auto result = test::deskew(scan, imu, kDeltaT);

  // Scan-end frame: point i is rotated by (theta_i - 90 deg); the samples
  // outside the window (pi rad/s) do not contribute.
  ASSERT_EQ(result->points.size(), 3U);
  EXPECT_NEAR(result->points[0].x, 0.0F, 1e-5F);
  EXPECT_NEAR(result->points[0].y, -1.0F, 1e-5F);
  EXPECT_NEAR(result->points[1].x, std::cos(M_PI / 4.0), 1e-5F);
  EXPECT_NEAR(result->points[1].y, -std::sin(M_PI / 4.0), 1e-5F);
  EXPECT_NEAR(result->points[2].x, 1.0F, 1e-5F);
  EXPECT_NEAR(result->points[2].y, 0.0F, 1e-5F);
}

TEST(DeskewWithImu, LogsTimingAndSampleCount) {
  const auto scan = makeScan(0, 3); // spans [0, 1e9] ns
  const std::vector<msensor::IMUData> imu{
      makeImu(0, 0.0F, 0.0F, 0.0F), makeImu(kNanoseconds / 2, 0.0F, 0.0F, 0.0F),
      makeImu(2 * kNanoseconds, 0.0F, 0.0F, 0.0F)}; // outside the window

  std::ostringstream log_stream;
  auto logger = std::make_shared<spdlog::logger>(
      "deskew-test",
      std::make_shared<spdlog::sinks::ostream_sink_mt>(log_stream));
  logger->set_level(spdlog::level::debug);

  const auto result = test::deskew(scan, imu, kDeltaT, logger);
  logger->flush();

  ASSERT_EQ(result->points.size(), 3U);
  const std::string log = log_stream.str();
  EXPECT_NE(log.find("Deskew took"), std::string::npos);
  EXPECT_NE(log.find("2 of 3 IMU samples fit the lidar range"),
            std::string::npos);
}

// A line per scan at info level was noise: the summary is debug, and a scan
// with no IMU sample is the caller's to count (Preprocessor::Stats), not a
// warning here.
TEST(DeskewWithImu, LogsNothingAtInfoLevelEvenWithoutImuSamples) {
  const auto scan = makeScan(0, 3);
  std::ostringstream log_stream;
  auto logger = std::make_shared<spdlog::logger>(
      "deskew-quiet",
      std::make_shared<spdlog::sinks::ostream_sink_mt>(log_stream));
  logger->set_level(spdlog::level::info);

  test::deskew(scan, {makeImu(0, 0.0F, 0.0F, 1.0F)}, kDeltaT, logger);
  test::deskew(scan, {}, kDeltaT, logger); // no sample in the window
  logger->flush();
  EXPECT_TRUE(log_stream.str().empty()) << log_stream.str();
}

TEST(DeskewWithImu, KeepsPointsAndMetadataWhenGyroIsZero) {
  mslam::Scan scan;
  scan.header.timestamp = 1234;
  scan.points.push_back(makePoint(1.0F, 0.0F, 0.0F, 10.0F));
  scan.points.push_back(makePoint(0.0F, 2.0F, 0.0F, 20.0F));
  scan.points.push_back(makePoint(0.0F, 0.0F, 3.0F, 30.0F));

  const std::vector<msensor::IMUData> imu{
      makeImu(1234, 0.0F, 0.0F, 0.0F),
      makeImu(1234 + kNanoseconds, 0.0F, 0.0F, 0.0F)};

  const auto result = test::deskew(scan, imu, kDeltaT);

  ASSERT_EQ(result->points.size(), scan.points.size());
  EXPECT_EQ(result->header.timestamp, scan.header.timestamp);
  for (std::size_t i = 0; i < scan.points.size(); ++i) {
    EXPECT_FLOAT_EQ(result->points[i].x, scan.points[i].x);
    EXPECT_FLOAT_EQ(result->points[i].y, scan.points[i].y);
    EXPECT_FLOAT_EQ(result->points[i].z, scan.points[i].z);
    EXPECT_FLOAT_EQ(result->points[i].intensity, scan.points[i].intensity);
  }
}

TEST(DeskewWithImu, RotatesEarlierPointsWithConstantAngularVelocity) {
  const auto scan = makeScan(0, 3); // points at t = 0, 0.5, 1.0 s
  const float gz = static_cast<float>(M_PI / 2.0); // 90 deg over the scan
  const std::vector<msensor::IMUData> imu{
      makeImu(0, 0.0F, 0.0F, gz), makeImu(kNanoseconds, 0.0F, 0.0F, gz)};

  const auto result = test::deskew(scan, imu, kDeltaT);

  ASSERT_EQ(result->points.size(), 3U);
  // The last point is in the scan-end frame and is unchanged.
  EXPECT_NEAR(result->points[2].x, 1.0F, 1e-5F);
  EXPECT_NEAR(result->points[2].y, 0.0F, 1e-5F);
  // Mid point: the remaining half of the rotation (-45 deg).
  EXPECT_NEAR(result->points[1].x, std::cos(M_PI / 4.0), 1e-5F);
  EXPECT_NEAR(result->points[1].y, -std::sin(M_PI / 4.0), 1e-5F);
  // First point: the whole rotation (-90 deg).
  EXPECT_NEAR(result->points[0].x, 0.0F, 1e-5F);
  EXPECT_NEAR(result->points[0].y, -1.0F, 1e-5F);
}

// Pins the reference frame on a synthetic pure rotation: a static landmark
// seen by a sensor turning at a constant rate is measured at a different
// bearing by every point; after deskewing, every measurement must agree and
// equal the landmark in the sensor frame at the LAST point's time.
TEST(DeskewWithImu, ExpressesPointsInTheSensorFrameAtTheScanEnd) {
  constexpr double kRate = 200000.0; // points per second
  constexpr std::size_t kPoints = 20001;
  constexpr double kYawRate = 1.2; // rad/s
  constexpr std::uint64_t kStart = 1'700'000'000'000'000'000ULL;
  const double duration = static_cast<double>(kPoints - 1) / kRate; // 0.1 s

  const Eigen::Vector3d landmark(4.0, -1.5, 0.7); // static, in the start frame
  const auto sensor_to_start = [&](double t) {
    return Eigen::AngleAxisd(kYawRate * t, Eigen::Vector3d::UnitZ())
        .toRotationMatrix();
  };

  mslam::Scan scan;
  scan.header.timestamp = kStart;
  for (std::size_t i = 0; i < kPoints; ++i) {
    const Eigen::Vector3d measured =
        sensor_to_start(static_cast<double>(i) / kRate).transpose() * landmark;
    scan.points.push_back(makePoint(static_cast<float>(measured.x()),
                                    static_cast<float>(measured.y()),
                                    static_cast<float>(measured.z())));
  }

  // 200 Hz gyro covering the scan.
  std::vector<msensor::IMUData> imu;
  for (std::uint64_t t = kStart; t <= kStart + 100'000'000ULL; t += 5'000'000) {
    imu.push_back(makeImu(t, 0.0F, 0.0F, static_cast<float>(kYawRate)));
  }

  const auto result = test::deskew(scan, imu, 1.0 / kRate);

  const Eigen::Vector3d expected =
      sensor_to_start(duration).transpose() * landmark;
  ASSERT_EQ(result->points.size(), kPoints);
  for (const std::size_t i :
       {std::size_t{0}, kPoints / 3, kPoints / 2, kPoints - 2, kPoints - 1}) {
    EXPECT_NEAR(result->points[i].x, expected.x(), 2e-5) << i;
    EXPECT_NEAR(result->points[i].y, expected.y(), 2e-5) << i;
    EXPECT_NEAR(result->points[i].z, expected.z(), 2e-5) << i;
  }
  // The last point is returned unchanged.
  EXPECT_EQ(result->points.back().x, scan.points.back().x);
  EXPECT_EQ(result->points.back().y, scan.points.back().y);
}

TEST(DeskewWithImu, HoldsAngularVelocityBeforeFirstSample) {
  const auto scan = makeScan(0, 2); // points at t = 0, 0.5 s
  const float gz = static_cast<float>(M_PI / 2.0);
  const std::vector<msensor::IMUData> imu{
      makeImu(kNanoseconds / 2, 0.0F, 0.0F, gz)};

  const auto result = test::deskew(scan, imu, kDeltaT);

  ASSERT_EQ(result->points.size(), 2U);
  // The last point is the reference.
  EXPECT_NEAR(result->points[1].x, 1.0F, 1e-5F);
  EXPECT_NEAR(result->points[1].y, 0.0F, 1e-5F);
  // From the scan start to 0.5 s the first sample's rate is held: the first
  // point is moved back by 45 deg.
  EXPECT_NEAR(result->points[0].x, std::cos(M_PI / 4.0), 1e-5F);
  EXPECT_NEAR(result->points[0].y, -std::sin(M_PI / 4.0), 1e-5F);
}

TEST(DeskewWithImu, UsesEachSampleOverItsOwnInterval) {
  const auto scan = makeScan(0, 3); // points at t = 0, 0.5, 1.0 s
  const std::vector<msensor::IMUData> imu{
      makeImu(0, 0.0F, 0.0F, 0.0F),
      makeImu(kNanoseconds / 2, 0.0F, 0.0F, static_cast<float>(M_PI))};

  const auto result = test::deskew(scan, imu, kDeltaT);

  ASSERT_EQ(result->points.size(), 3U);
  // First interval uses the zero-rate sample: points 0 and 1 are in the same
  // frame, 90 deg behind the end frame (second interval: pi rad/s over 0.5 s).
  EXPECT_NEAR(result->points[2].x, 1.0F, 1e-5F);
  EXPECT_NEAR(result->points[2].y, 0.0F, 1e-5F);
  EXPECT_NEAR(result->points[1].x, 0.0F, 1e-5F);
  EXPECT_NEAR(result->points[1].y, -1.0F, 1e-5F);
  EXPECT_NEAR(result->points[0].x, 0.0F, 1e-5F);
  EXPECT_NEAR(result->points[0].y, -1.0F, 1e-5F);
}

TEST(DeskewWithImu, RotatesAboutYAxis) {
  mslam::Scan scan;
  scan.header.timestamp = 0;
  scan.points.push_back(makePoint(0.0F, 0.0F, 1.0F));
  scan.points.push_back(makePoint(0.0F, 0.0F, 1.0F));

  const std::vector<msensor::IMUData> imu{
      makeImu(0, 0.0F, static_cast<float>(M_PI), 0.0F),
      makeImu(kNanoseconds / 2, 0.0F, static_cast<float>(M_PI), 0.0F)};

  const auto result = test::deskew(scan, imu, kDeltaT);

  ASSERT_EQ(result->points.size(), 2U);
  // The last point is the reference: unchanged.
  EXPECT_NEAR(result->points[1].z, 1.0F, 1e-5F);
  // (0, 0, 1) rotated -90 deg about +Y becomes (-1, 0, 0).
  EXPECT_NEAR(result->points[0].x, -1.0F, 1e-5F);
  EXPECT_NEAR(result->points[0].y, 0.0F, 1e-5F);
  EXPECT_NEAR(result->points[0].z, 0.0F, 1e-5F);
}

TEST(DeskewWithImu, AcceptsUnsortedSamples) {
  const auto scan = makeScan(0, 3);
  const float gz = static_cast<float>(M_PI / 2.0);
  const std::vector<msensor::IMUData> imu{makeImu(kNanoseconds, 0.0F, 0.0F, gz),
                                          makeImu(0, 0.0F, 0.0F, gz)};

  const auto result = test::deskew(scan, imu, kDeltaT);

  ASSERT_EQ(result->points.size(), 3U);
  EXPECT_NEAR(result->points[2].x, 1.0F, 1e-5F);
  EXPECT_NEAR(result->points[2].y, 0.0F, 1e-5F);
  EXPECT_NEAR(result->points[0].x, 0.0F, 1e-5F);
  EXPECT_NEAR(result->points[0].y, -1.0F, 1e-5F);
}

// Reference implementation: the straightforward per-point rotation increment
// that deskewInto() memoizes. The two must agree bit for bit.
std::vector<mslam::Point> referenceDeskew(const mslam::Scan &scan,
                                          std::vector<msensor::IMUData> samples,
                                          double delta_t) {
  const auto rotation_increment = [](const Eigen::Vector3d &omega, double dt) {
    const double angle = omega.norm() * dt;
    if (!(angle > 0.0) || !std::isfinite(angle)) {
      return Eigen::Matrix3d::Identity().eval();
    }
    return Eigen::AngleAxisd(angle, omega.normalized())
        .toRotationMatrix()
        .eval();
  };
  const auto omega_of = [](const msensor::IMUData &s) {
    return Eigen::Vector3d(s.gx, s.gy, s.gz);
  };

  std::sort(samples.begin(), samples.end(), [](const auto &a, const auto &b) {
    return a.header.timestamp < b.header.timestamp;
  });
  const double start = static_cast<double>(scan.header.timestamp);
  const double step = delta_t * 1e9;
  std::vector<mslam::Point> out(scan.points.size());
  // Rotation over the whole scan, per IMU interval; its inverse is the
  // starting orientation (scan-end reference frame).
  const double end = start + static_cast<double>(scan.points.size() - 1) * step;
  Eigen::Matrix3d total = Eigen::Matrix3d::Identity();
  {
    double time = start;
    Eigen::Vector3d rate = omega_of(samples.front());
    for (std::size_t k = 1; k < samples.size(); ++k) {
      const double boundary = static_cast<double>(samples[k].header.timestamp);
      total *= rotation_increment(rate, (boundary - time) / 1e9);
      time = boundary;
      rate = omega_of(samples[k]);
    }
    total *= rotation_increment(rate, (end - time) / 1e9);
  }
  Eigen::Matrix3d orientation = total.transpose();
  double previous = start;
  std::size_t index = 0;
  Eigen::Vector3d omega = omega_of(samples.front());
  for (std::size_t i = 0; i < scan.points.size(); ++i) {
    const double t = start + static_cast<double>(i) * step;
    while (index + 1 < samples.size() &&
           static_cast<double>(samples[index + 1].header.timestamp) <= t) {
      const double boundary =
          static_cast<double>(samples[index + 1].header.timestamp);
      orientation *= rotation_increment(omega, (boundary - previous) / 1e9);
      previous = boundary;
      omega = omega_of(samples[++index]);
    }
    orientation *= rotation_increment(omega, (t - previous) / 1e9);
    previous = t;
    const auto &p = scan.points[i];
    const Eigen::Vector3d q = orientation * Eigen::Vector3d(p.x, p.y, p.z);
    out[i] = makePoint(static_cast<float>(q.x()), static_cast<float>(q.y()),
                       static_cast<float>(q.z()), p.intensity);
  }
  return out;
}

TEST(Deskew, MemoizedRotationIncrementsMatchTheReferenceBitForBit) {
  // Realistic epoch-scale timestamps: nanosecond values near 1.7e18 are
  // quantized in a double, so consecutive point steps differ slightly and the
  // memo sees several distinct time steps per IMU interval.
  constexpr double kDelta = 1.0 / 200000.0;
  mslam::Scan scan;
  scan.header.timestamp = 1'700'000'000'123'456'789ULL;
  std::mt19937 rng(8);
  std::uniform_real_distribution<float> coordinate(-10.0F, 10.0F);
  for (int i = 0; i < 6000; ++i) {
    scan.points.push_back(
        makePoint(coordinate(rng), coordinate(rng), coordinate(rng), 5.0F));
  }

  std::vector<msensor::IMUData> imu;
  std::uniform_real_distribution<float> rate(-2.0F, 2.0F);
  for (int i = 0; i < 8; ++i) {
    imu.push_back(makeImu(scan.header.timestamp + i * 4'000'000ULL, rate(rng),
                          rate(rng), rate(rng)));
  }
  // One stationary interval: zero angular velocity gives identity increments.
  imu[3].gx = imu[3].gy = imu[3].gz = 0.0F;

  mslam::PointCloud out;
  ASSERT_TRUE(mslam::deskewInto(scan, imu, kDelta, nullptr, out));
  const auto expected = referenceDeskew(scan, imu, kDelta);
  ASSERT_EQ(out.size(), expected.size());
  for (std::size_t i = 0; i < out.size(); ++i) {
    ASSERT_EQ(out[i].x, expected[i].x) << i;
    ASSERT_EQ(out[i].y, expected[i].y) << i;
    ASSERT_EQ(out[i].z, expected[i].z) << i;
  }

  // The scan-returning overload gives the same points.
  const auto shared = test::deskew(scan, imu, kDelta);
  ASSERT_EQ(shared->points.size(), out.size());
  EXPECT_EQ(shared->points[100].x, out[100].x);
}

TEST(Deskew, DeskewIntoReportsWhenThereIsNothingToDo) {
  mslam::Scan scan;
  scan.header.timestamp = 5ULL * kNanoseconds;
  scan.points.push_back(makePoint(1.0F, 0.0F, 0.0F));
  scan.points.push_back(makePoint(0.0F, 1.0F, 0.0F));

  mslam::PointCloud out(3);
  // No IMU sample inside the scan window: the caller keeps the input points.
  EXPECT_FALSE(mslam::deskewInto(scan, {}, kDeltaT, nullptr, out));
  EXPECT_EQ(out.size(), 3U); // untouched

  mslam::Scan empty;
  EXPECT_TRUE(mslam::deskewInto(empty, {}, kDeltaT, nullptr, out));
  EXPECT_TRUE(out.empty());

  EXPECT_THROW(mslam::deskewInto(scan, {}, 0.0, nullptr, out),
               std::invalid_argument);
}

// ---------------------------------------------------------------------------
// Rotation and translation deskew: deskewSelected() and its helpers.

std::vector<std::uint32_t> allIndices(std::size_t count) {
  std::vector<std::uint32_t> indices(count);
  for (std::size_t i = 0; i < count; ++i) {
    indices[i] = static_cast<std::uint32_t>(i);
  }
  return indices;
}

TEST(DeskewModes, TokensRoundTripAndAnUnknownOneHasNoMode) {
  EXPECT_EQ(mslam::toString(mslam::DeskewMode::Off), "off");
  EXPECT_EQ(mslam::toString(mslam::DeskewMode::RotationOnly), "rotation-only");
  EXPECT_EQ(mslam::toString(mslam::DeskewMode::Translation), "translation");
  for (const auto mode :
       {mslam::DeskewMode::Off, mslam::DeskewMode::RotationOnly,
        mslam::DeskewMode::Translation}) {
    EXPECT_EQ(mslam::parseDeskewMode(mslam::toString(mode)), mode);
  }
  EXPECT_EQ(mslam::parseDeskewMode("spline"), std::nullopt);
  EXPECT_EQ(mslam::parseDeskewMode(""), std::nullopt);
  EXPECT_EQ(mslam::deskewModeFor(false, true), mslam::DeskewMode::Off);
  EXPECT_EQ(mslam::deskewModeFor(true, false), mslam::DeskewMode::RotationOnly);
  EXPECT_EQ(mslam::deskewModeFor(true, true), mslam::DeskewMode::Translation);
}

TEST(PointOffset, IsTheRoundedTimeOfThePointAndMatchesTheSynchronizersScanEnd) {
  EXPECT_EQ(mslam::pointOffsetNs(0, 200000), 0);
  EXPECT_EQ(mslam::pointOffsetNs(1, 200000), 5000);
  EXPECT_EQ(mslam::pointOffsetNs(9599, 200000), 47'995'000);
  // A rate that does not divide 1e9: rounded to the nearest nanosecond.
  EXPECT_EQ(mslam::pointOffsetNs(1, 199999), 5000);
  EXPECT_EQ(mslam::pointOffsetNs(3, 150000), 20000);
  EXPECT_EQ(mslam::pointOffsetNs(1, 3), 333'333'333);
  EXPECT_EQ(mslam::pointOffsetNs(2, 3), 666'666'667);

  // The scan end is the one the IMU window is cut at, whatever the rate.
  for (const unsigned rate : {200000U, 199999U, 150000U, 123457U, 3U}) {
    for (const std::size_t count : {std::size_t{1}, std::size_t{2},
                                    std::size_t{9600}, std::size_t{9601}}) {
      mslam::Scan scan;
      scan.header.timestamp = 1'700'000'000'123'456'789ULL;
      scan.points.resize(count);
      const auto end = mslam::scanEndTimestamp(scan, rate);
      ASSERT_TRUE(end.has_value());
      EXPECT_EQ(static_cast<std::int64_t>(*end - scan.header.timestamp),
                mslam::pointOffsetNs(count - 1, rate))
          << rate << " " << count;
    }
  }
}

TEST(SelectRawPoints, DropsMissesAndUsesTheRawRange) {
  mslam::PointCloud points;
  points.push_back(makePoint(0.0F, 0.0F, 0.0F, 9.0F)); // 0: a miss
  points.push_back(makePoint(0.5F, 0.0F, 0.0F));       // 1: too close
  points.push_back(makePoint(1.0F, 0.0F, 0.0F));       // 2: exactly the limit
  points.push_back(makePoint(0.0F, 0.0F, -2.0F));      // 3
  points.push_back(makePoint(std::nanf(""), 0.0F, 1.0F)); // 4: not a number
  points.push_back(makePoint(0.0F, 0.0F, 1e-30F)); // 5: tiny but not a miss

  std::vector<std::uint32_t> indices{99};
  mslam::selectRawPoints(points, 1.0F, indices);
  EXPECT_EQ(indices, (std::vector<std::uint32_t>{2, 3}));

  // A zero minimum: only the misses and NaN go (0 >= 0 holds for a point at
  // the origin, but a miss is not a measurement).
  mslam::selectRawPoints(points, 0.0F, indices);
  EXPECT_EQ(indices, (std::vector<std::uint32_t>{1, 2, 3, 5}));

  // A negative minimum disables the range test, not the miss test.
  mslam::selectRawPoints(points, -1.0F, indices);
  EXPECT_EQ(indices, (std::vector<std::uint32_t>{1, 2, 3, 4, 5}));
}

TEST(DeskewMotionLimit, ScalesAFasterVelocityDownAndLeavesTheRestAlone) {
  mslam::DeskewMotion motion;
  motion.translate = true;
  motion.velocity_end_body = Eigen::Vector3d(3.0, 0.0, 4.0); // 5 m/s
  EXPECT_FALSE(mslam::limitDeskewSpeed(motion));
  EXPECT_EQ(motion.velocity_end_body, Eigen::Vector3d(3.0, 0.0, 4.0));

  motion.velocity_end_body = Eigen::Vector3d(0.0, -60.0, 80.0); // 100 m/s
  EXPECT_TRUE(mslam::limitDeskewSpeed(motion));
  EXPECT_NEAR(motion.velocity_end_body.norm(), mslam::kMaxDeskewSpeed, 1e-12);
  EXPECT_NEAR(motion.velocity_end_body.y(), -0.6 * mslam::kMaxDeskewSpeed,
              1e-12);

  // Not translating: the velocity is ignored, nothing to limit.
  motion.translate = false;
  motion.velocity_end_body = Eigen::Vector3d(1000.0, 0.0, 0.0);
  EXPECT_FALSE(mslam::limitDeskewSpeed(motion));
}

// A sensor translating AND yawing past static landmarks. Every measurement of
// a landmark, taken at a different time and pose, must land on the landmark in
// the sensor frame at the LAST point's time. Epoch-scale stamps: the time
// arithmetic must not lose nanoseconds.
class TranslatingYawingSensor : public ::testing::Test {
protected:
  static constexpr double kRate = 200000.0; // points per second
  static constexpr std::size_t kPoints = 20001;
  static constexpr double kYawRate = 1.2; // rad/s
  static constexpr std::uint64_t kStart = 1'700'000'000'123'456'789ULL;
  const Eigen::Vector3d velocity_world{1.2, -0.4, 0.3}; // m/s

  Eigen::Matrix3d orientationAt(double t) const {
    return Eigen::AngleAxisd(kYawRate * t, Eigen::Vector3d::UnitZ())
        .toRotationMatrix();
  }
  Eigen::Vector3d positionAt(double t) const { return velocity_world * t; }

  // One landmark per point, so that a wrong correction of any point shows.
  Eigen::Vector3d landmark(std::size_t i) const {
    return {3.0 + 0.0001 * static_cast<double>(i % 977),
            -2.0 + 0.0002 * static_cast<double>(i % 641),
            0.5 + 0.0003 * static_cast<double>(i % 313)};
  }

  mslam::Scan makeMeasuredScan() const {
    mslam::Scan scan;
    scan.header.timestamp = kStart;
    for (std::size_t i = 0; i < kPoints; ++i) {
      const double t = static_cast<double>(i) / kRate;
      const Eigen::Vector3d measured =
          orientationAt(t).transpose() * (landmark(i) - positionAt(t));
      scan.points.push_back(makePoint(
          static_cast<float>(measured.x()), static_cast<float>(measured.y()),
          static_cast<float>(measured.z()), static_cast<float>(i % 100)));
    }
    return scan;
  }

  std::vector<msensor::IMUData> gyro(double bias_z = 0.0) const {
    std::vector<msensor::IMUData> imu;
    // 200 Hz, with samples outside the window that must be ignored.
    imu.push_back(makeImu(kStart - 5'000'000ULL, 0.0F, 0.0F, 50.0F));
    for (std::uint64_t t = kStart; t <= kStart + 100'000'000ULL;
         t += 5'000'000) {
      imu.push_back(
          makeImu(t, 0.0F, 0.0F, static_cast<float>(kYawRate + bias_z)));
    }
    imu.push_back(makeImu(kStart + 100'000'001ULL, 0.0F, 0.0F, 50.0F));
    return imu;
  }

  Eigen::Vector3d expectedAtScanEnd(std::size_t i) const {
    const double t_end = static_cast<double>(kPoints - 1) / kRate;
    return orientationAt(t_end).transpose() * (landmark(i) - positionAt(t_end));
  }
};

TEST_F(TranslatingYawingSensor, PointsLandOnTheLandmarksInTheScanEndFrame) {
  const auto scan = makeMeasuredScan();
  const auto imu = gyro();
  const double t_end = static_cast<double>(kPoints - 1) / kRate;

  mslam::DeskewMotion motion;
  motion.translate = true;
  motion.velocity_end_body = orientationAt(t_end).transpose() * velocity_world;

  mslam::PointCloud out;
  ASSERT_TRUE(mslam::deskewSelected(scan, allIndices(kPoints), imu, 200000,
                                    motion, out));
  ASSERT_EQ(out.size(), kPoints);
  for (std::size_t i = 0; i < kPoints; i += 7) {
    const Eigen::Vector3d expected = expectedAtScanEnd(i);
    ASSERT_NEAR(out[i].x, expected.x(), 3e-5) << i;
    ASSERT_NEAR(out[i].y, expected.y(), 3e-5) << i;
    ASSERT_NEAR(out[i].z, expected.z(), 3e-5) << i;
    ASSERT_EQ(out[i].intensity, scan.points[i].intensity) << i;
  }
  // The last point is returned unchanged.
  EXPECT_EQ(out.back().x, scan.points.back().x);
  EXPECT_EQ(out.back().y, scan.points.back().y);
  EXPECT_EQ(out.back().z, scan.points.back().z);

  // Without the translation the first point is off by v * 0.1 s: the test
  // above does check the translation.
  motion.translate = false;
  mslam::PointCloud rotation_only;
  ASSERT_TRUE(mslam::deskewSelected(scan, allIndices(kPoints), imu, 200000,
                                    motion, rotation_only));
  const Eigen::Vector3d expected = expectedAtScanEnd(0);
  EXPECT_GT((Eigen::Vector3d(rotation_only[0].x, rotation_only[0].y,
                             rotation_only[0].z) -
             expected)
                .norm(),
            0.1);
}

TEST_F(TranslatingYawingSensor, ASubsetGivesTheSamePointsAsTheFullScan) {
  const auto scan = makeMeasuredScan();
  const auto imu = gyro();
  const double t_end = static_cast<double>(kPoints - 1) / kRate;
  mslam::DeskewMotion motion;
  motion.translate = true;
  motion.velocity_end_body = orientationAt(t_end).transpose() * velocity_world;

  std::vector<std::uint32_t> subset;
  for (std::size_t i = 0; i < kPoints; ++i) {
    if (i % 5 != 2 && (i / 300) % 3 != 1) { // gaps of different lengths
      subset.push_back(static_cast<std::uint32_t>(i));
    }
  }
  mslam::PointCloud full;
  mslam::PointCloud part;
  ASSERT_TRUE(mslam::deskewSelected(scan, allIndices(kPoints), imu, 200000,
                                    motion, full));
  ASSERT_TRUE(mslam::deskewSelected(scan, subset, imu, 200000, motion, part));
  ASSERT_EQ(part.size(), subset.size());
  for (std::size_t k = 0; k < subset.size(); ++k) {
    // Not bit for bit (the rotation is built up in different steps).
    ASSERT_NEAR(part[k].x, full[subset[k]].x, 2e-6) << k;
    ASSERT_NEAR(part[k].y, full[subset[k]].y, 2e-6) << k;
    ASSERT_NEAR(part[k].z, full[subset[k]].z, 2e-6) << k;
    ASSERT_EQ(part[k].intensity, full[subset[k]].intensity) << k;
  }
}

TEST_F(TranslatingYawingSensor, TheGyroBiasIsSubtractedInTheTotalAndTheSweep) {
  const auto scan = makeMeasuredScan();
  constexpr double kBias = 0.25; // exactly representable as a float
  mslam::DeskewMotion with_bias;
  with_bias.gyro_bias = Eigen::Vector3d(0.0, 0.0, kBias);
  mslam::DeskewMotion no_bias;

  mslam::PointCloud biased;
  mslam::PointCloud reference;
  ASSERT_TRUE(mslam::deskewSelected(scan, allIndices(kPoints), gyro(kBias),
                                    200000, with_bias, biased));
  ASSERT_TRUE(mslam::deskewSelected(scan, allIndices(kPoints), gyro(), 200000,
                                    no_bias, reference));
  ASSERT_EQ(biased.size(), reference.size());
  for (std::size_t i = 0; i < kPoints; i += 11) {
    ASSERT_NEAR(biased[i].x, reference[i].x, 1e-5) << i;
    ASSERT_NEAR(biased[i].y, reference[i].y, 1e-5) << i;
    ASSERT_NEAR(biased[i].z, reference[i].z, 1e-5) << i;
  }
}

TEST(DeskewSelected, AGyroReadingEqualToTheBiasLeavesThePointsUnchanged) {
  mslam::Scan scan;
  scan.header.timestamp = 1'700'000'000'000'000'000ULL;
  for (int i = 0; i < 400; ++i) {
    scan.points.push_back(makePoint(1.0F + 0.01F * static_cast<float>(i), -2.0F,
                                    0.5F * static_cast<float>(i % 7), 3.0F));
  }
  const std::vector<msensor::IMUData> imu{
      makeImu(scan.header.timestamp, 0.25F, -0.5F, 0.125F),
      makeImu(scan.header.timestamp + 1'000'000ULL, 0.25F, -0.5F, 0.125F)};
  mslam::DeskewMotion motion;
  motion.gyro_bias = Eigen::Vector3d(0.25, -0.5, 0.125);

  mslam::PointCloud out;
  ASSERT_TRUE(mslam::deskewSelected(scan, allIndices(scan.points.size()), imu,
                                    200000, motion, out));
  ASSERT_EQ(out.size(), scan.points.size());
  for (std::size_t i = 0; i < out.size(); ++i) {
    EXPECT_EQ(out[i].x, scan.points[i].x) << i;
    EXPECT_EQ(out[i].y, scan.points[i].y) << i;
    EXPECT_EQ(out[i].z, scan.points[i].z) << i;
    EXPECT_EQ(out[i].intensity, scan.points[i].intensity) << i;
  }
}

TEST(DeskewSelected, AMissStaysAtTheOriginWhateverTheMotion) {
  mslam::Scan scan;
  scan.header.timestamp = 5ULL * kNanoseconds;
  scan.points.push_back(makePoint(2.0F, 0.0F, 0.0F, 10.0F));
  scan.points.push_back(makePoint(0.0F, 0.0F, 0.0F, 7.0F)); // a miss
  scan.points.push_back(makePoint(2.0F, 0.0F, 0.0F, 30.0F));
  const std::vector<msensor::IMUData> imu{
      makeImu(5ULL * kNanoseconds, 0.0F, 0.0F, 1.0F)};
  mslam::DeskewMotion motion;
  motion.translate = true;
  motion.velocity_end_body = Eigen::Vector3d(5.0, -3.0, 1.0);

  mslam::PointCloud out;
  ASSERT_TRUE(mslam::deskewSelected(scan, allIndices(3), imu, 3, motion, out));
  ASSERT_EQ(out.size(), 3U);
  EXPECT_EQ(out[1].x, 0.0F);
  EXPECT_EQ(out[1].y, 0.0F);
  EXPECT_EQ(out[1].z, 0.0F);
  EXPECT_EQ(out[1].intensity, 7.0F);
  // The real points moved: the first one by -v * tau (tau = 2/3 s) after the
  // rotation of the first interval, the last one not at all.
  EXPECT_NE(out[0].x, 2.0F);
  EXPECT_NEAR(out[2].x, 2.0F, 1e-6F);
  EXPECT_NEAR(out[2].y, 0.0F, 1e-6F);
}

TEST(DeskewSelected, ZeroMotionGivesTheRotationOnlyResultOfTheOldPath) {
  // Not bit for bit (integer offsets instead of doubles), but within float
  // rounding. Small stamps: the old path's double nanoseconds are exact there.
  constexpr double kDelta = 1.0 / 200000.0;
  mslam::Scan scan;
  scan.header.timestamp = 1'000'000'000ULL;
  std::mt19937 rng(11);
  std::uniform_real_distribution<float> coordinate(-3.0F, 3.0F);
  for (int i = 0; i < 6000; ++i) {
    scan.points.push_back(
        makePoint(coordinate(rng), coordinate(rng), coordinate(rng), 5.0F));
  }
  std::vector<msensor::IMUData> imu;
  std::uniform_real_distribution<float> rate(-2.0F, 2.0F);
  for (int i = 0; i < 8; ++i) {
    imu.push_back(makeImu(scan.header.timestamp + i * 4'000'000ULL, rate(rng),
                          rate(rng), rate(rng)));
  }

  mslam::PointCloud old_path;
  ASSERT_TRUE(mslam::deskewInto(scan, imu, kDelta, nullptr, old_path));
  for (const bool translate : {false, true}) {
    mslam::DeskewMotion motion; // zero velocity and bias
    motion.translate = translate;
    mslam::PointCloud out;
    ASSERT_TRUE(mslam::deskewSelected(scan, allIndices(6000), imu, 200000,
                                      motion, out));
    ASSERT_EQ(out.size(), old_path.size());
    for (std::size_t i = 0; i < out.size(); ++i) {
      ASSERT_NEAR(out[i].x, old_path[i].x, 1e-6) << i;
      ASSERT_NEAR(out[i].y, old_path[i].y, 1e-6) << i;
      ASSERT_NEAR(out[i].z, old_path[i].z, 1e-6) << i;
    }
  }
}

// Reference implementation of the same algorithm without the memo and with the
// samples spelled out: the memoized sweep must agree with it bit for bit.
std::vector<mslam::Point> referenceDeskewSelected(
    const mslam::Scan &scan, const std::vector<std::uint32_t> &indices,
    std::vector<msensor::IMUData> samples, unsigned points_per_second,
    const mslam::DeskewMotion &motion) {
  const auto rotation_increment = [](const Eigen::Vector3d &omega, double dt) {
    const double angle = omega.norm() * dt;
    if (!(angle > 0.0) || !std::isfinite(angle)) {
      return Eigen::Matrix3d::Identity().eval();
    }
    return Eigen::AngleAxisd(angle, omega.normalized())
        .toRotationMatrix()
        .eval();
  };
  const auto offset_of = [&](std::size_t i) {
    return std::llround(static_cast<double>(i) * 1e9 /
                        static_cast<double>(points_per_second));
  };
  const std::int64_t end = offset_of(scan.points.size() - 1);
  struct Sample {
    std::int64_t offset;
    Eigen::Vector3d omega;
  };
  std::vector<Sample> window;
  for (const auto &s : samples) {
    const auto offset =
        static_cast<std::int64_t>(s.header.timestamp - scan.header.timestamp);
    if (offset >= 0 && offset <= end) {
      window.push_back(
          {offset, Eigen::Vector3d(s.gx, s.gy, s.gz) - motion.gyro_bias});
    }
  }
  std::stable_sort(
      window.begin(), window.end(),
      [](const Sample &a, const Sample &b) { return a.offset < b.offset; });
  Eigen::Matrix3d total = Eigen::Matrix3d::Identity();
  {
    std::int64_t time = 0;
    Eigen::Vector3d rate = window.front().omega;
    for (std::size_t k = 1; k < window.size(); ++k) {
      total *= rotation_increment(
          rate, static_cast<double>(window[k].offset - time) * 1e-9);
      time = window[k].offset;
      rate = window[k].omega;
    }
    total *= rotation_increment(rate, static_cast<double>(end - time) * 1e-9);
  }
  Eigen::Matrix3d orientation = total.transpose();
  std::int64_t previous = 0;
  std::size_t index = 0;
  Eigen::Vector3d omega = window.front().omega;
  std::vector<mslam::Point> out;
  for (const std::uint32_t i : indices) {
    const std::int64_t t = offset_of(i);
    while (index + 1 < window.size() && window[index + 1].offset <= t) {
      orientation *= rotation_increment(
          omega,
          static_cast<double>(window[index + 1].offset - previous) * 1e-9);
      previous = window[index + 1].offset;
      omega = window[++index].omega;
    }
    orientation *=
        rotation_increment(omega, static_cast<double>(t - previous) * 1e-9);
    previous = t;
    const auto &p = scan.points[i];
    Eigen::Vector3d q = orientation * Eigen::Vector3d(p.x, p.y, p.z);
    if (motion.translate) {
      q -= motion.velocity_end_body * (static_cast<double>(end - t) * 1e-9);
    }
    out.push_back(makePoint(static_cast<float>(q.x()),
                            static_cast<float>(q.y()),
                            static_cast<float>(q.z()), p.intensity));
  }
  return out;
}

TEST(DeskewSelected, MemoizedSweepMatchesTheReferenceBitForBit) {
  mslam::Scan scan;
  scan.header.timestamp = 1'700'000'000'123'456'789ULL;
  std::mt19937 rng(8);
  std::uniform_real_distribution<float> coordinate(-10.0F, 10.0F);
  for (int i = 0; i < 6000; ++i) {
    scan.points.push_back(
        makePoint(coordinate(rng), coordinate(rng), coordinate(rng), 5.0F));
  }
  std::vector<msensor::IMUData> imu;
  std::uniform_real_distribution<float> rate(-2.0F, 2.0F);
  for (int i = 0; i < 8; ++i) {
    imu.push_back(makeImu(scan.header.timestamp + i * 4'000'000ULL, rate(rng),
                          rate(rng), rate(rng)));
  }
  imu[3].gx = imu[3].gy = imu[3].gz = 0.0F; // a stationary interval
  imu.push_back(makeImu(scan.header.timestamp - 1, 9.0F, 9.0F, 9.0F));

  std::vector<std::uint32_t> indices;
  for (std::uint32_t i = 0; i < 6000; ++i) {
    if ((i % 11) != 3 && (i / 100) % 4 != 2) {
      indices.push_back(i);
    }
  }
  mslam::DeskewMotion motion;
  motion.gyro_bias = Eigen::Vector3d(0.01, -0.02, 0.005);
  motion.velocity_end_body = Eigen::Vector3d(1.5, -0.25, 0.0625);
  motion.translate = true;

  mslam::PointCloud out;
  ASSERT_TRUE(mslam::deskewSelected(scan, indices, imu, 200000, motion, out));
  const auto expected =
      referenceDeskewSelected(scan, indices, imu, 200000, motion);
  ASSERT_EQ(out.size(), expected.size());
  for (std::size_t i = 0; i < out.size(); ++i) {
    ASSERT_EQ(out[i].x, expected[i].x) << i;
    ASSERT_EQ(out[i].y, expected[i].y) << i;
    ASSERT_EQ(out[i].z, expected[i].z) << i;
  }
}

TEST(DeskewSelected, TheWindowIsInclusiveAtBothEndsAndIgnoresTheRest) {
  // Three points at t = 0, 0.5, 1.0 s (rate 2).
  const auto scan = makeScan(7ULL * kNanoseconds, 3);
  const float gz = static_cast<float>(M_PI / 2.0);
  const auto run = [&](std::vector<msensor::IMUData> imu) {
    mslam::PointCloud out;
    const bool ok = mslam::deskewSelected(scan, allIndices(3), imu, 2, {}, out);
    return std::make_pair(ok, out);
  };
  const std::uint64_t t0 = 7ULL * kNanoseconds;

  // One sample exactly at the start: used (held over the whole scan).
  auto [ok_start, at_start] = run({makeImu(t0, 0.0F, 0.0F, gz)});
  ASSERT_TRUE(ok_start);
  EXPECT_NEAR(at_start[0].y, -1.0F, 1e-5F);

  // One sample exactly at the end: used too (held backward).
  auto [ok_end, at_end] = run({makeImu(t0 + kNanoseconds, 0.0F, 0.0F, gz)});
  ASSERT_TRUE(ok_end);
  EXPECT_NEAR(at_end[0].y, -1.0F, 1e-5F);

  // One nanosecond outside on either side: nothing to deskew with.
  EXPECT_FALSE(run({makeImu(t0 - 1, 0.0F, 0.0F, gz)}).first);
  EXPECT_FALSE(run({makeImu(t0 + kNanoseconds + 1, 0.0F, 0.0F, gz)}).first);
  EXPECT_FALSE(run({}).first);
}

TEST(DeskewSelected, ReportsAndRejectsWhatItCannotDo) {
  const auto scan = makeScan(5ULL * kNanoseconds, 3);
  const std::vector<msensor::IMUData> imu{
      makeImu(5ULL * kNanoseconds, 0.0F, 0.0F, 1.0F)};
  mslam::PointCloud out(4);

  // No sample in the window: false, and the output is not touched.
  EXPECT_FALSE(mslam::deskewSelected(scan, allIndices(3), {}, 2, {}, out));
  EXPECT_EQ(out.size(), 4U);

  EXPECT_THROW(mslam::deskewSelected(scan, allIndices(3), imu, 0, {}, out),
               std::invalid_argument);
  EXPECT_THROW(mslam::deskewSelected(scan, std::vector<std::uint32_t>{0, 2, 1},
                                     imu, 2, {}, out),
               std::invalid_argument);
  EXPECT_THROW(mslam::deskewSelected(scan, std::vector<std::uint32_t>{0, 3},
                                     imu, 2, {}, out),
               std::out_of_range);

  // An empty selection and an empty scan are done: true and empty.
  ASSERT_TRUE(mslam::deskewSelected(scan, {}, imu, 2, {}, out));
  EXPECT_TRUE(out.empty());
  out.resize(2);
  ASSERT_TRUE(mslam::deskewSelected(mslam::Scan{}, {}, {}, 2, {}, out));
  EXPECT_TRUE(out.empty());
}

TEST(DeskewSelected, HoldsTheFirstSampleBackwardAndTheLastForward) {
  // Points at t = 0, 0.5, 1.0 s; the only samples are at 0.25 s (pi rad/s) and
  // 0.75 s (0). The first is held back to t = 0 and over [0.25, 0.75], the last
  // forward to the scan end: pi rad/s over 0.75 s, then nothing.
  const auto scan = makeScan(0, 3);
  const std::vector<msensor::IMUData> imu{
      makeImu(kNanoseconds / 4, 0.0F, 0.0F, static_cast<float>(M_PI)),
      makeImu(3 * kNanoseconds / 4, 0.0F, 0.0F, 0.0F)};
  mslam::PointCloud out;
  ASSERT_TRUE(mslam::deskewSelected(scan, allIndices(3), imu, 2, {}, out));
  // After 0.75 s the sensor has turned 135 deg and stays there, so the points
  // at 0.75 s and later are in the end frame; the first point is 135 deg back.
  EXPECT_NEAR(out[2].x, 1.0F, 1e-5F);
  EXPECT_NEAR(out[2].y, 0.0F, 1e-5F);
  // t = 0.5 s: 0.25 s of pi rad/s remain until 0.75 s: 45 deg back.
  EXPECT_NEAR(out[1].x, std::cos(M_PI / 4.0), 1e-5F);
  EXPECT_NEAR(out[1].y, -std::sin(M_PI / 4.0), 1e-5F);
  // t = 0: 135 deg back.
  EXPECT_NEAR(out[0].x, std::cos(3.0 * M_PI / 4.0), 1e-5F);
  EXPECT_NEAR(out[0].y, -std::sin(3.0 * M_PI / 4.0), 1e-5F);
}

TEST(DeskewSelected, AcceptsUnsortedSamples) {
  const auto scan = makeScan(0, 3);
  const float gz = static_cast<float>(M_PI / 2.0);
  const std::vector<msensor::IMUData> imu{makeImu(kNanoseconds, 0.0F, 0.0F, gz),
                                          makeImu(0, 0.0F, 0.0F, gz)};
  mslam::PointCloud out;
  ASSERT_TRUE(mslam::deskewSelected(scan, allIndices(3), imu, 2, {}, out));
  EXPECT_NEAR(out[2].x, 1.0F, 1e-5F);
  EXPECT_NEAR(out[0].x, 0.0F, 1e-5F);
  EXPECT_NEAR(out[0].y, -1.0F, 1e-5F);
}

} // namespace
