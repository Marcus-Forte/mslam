#include "mslam/slam/ImuExtrinsic.hh"

#include "mslam/slam/ImuMath.hh"
#include "mslam/slam/Transform.hh"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace {

constexpr std::uint64_t kStartNs = 1'000'000'000ULL;
constexpr std::uint64_t kPeriodNs = 5'000'000ULL; // 200 Hz, as the Mid-360

msensor::IMUData sample(std::uint64_t stamp_ns, const Eigen::Vector3d &gyro,
                        const Eigen::Vector3d &force) {
  msensor::IMUData imu{};
  imu.header.timestamp = stamp_ns;
  imu.header.sequence_number = 7;
  imu.gx = static_cast<float>(gyro.x());
  imu.gy = static_cast<float>(gyro.y());
  imu.gz = static_cast<float>(gyro.z());
  imu.ax = static_cast<float>(force.x());
  imu.ay = static_cast<float>(force.y());
  imu.az = static_cast<float>(force.z());
  return imu;
}

Eigen::Vector3d gyroOf(const msensor::IMUData &imu) {
  return {imu.gx, imu.gy, imu.gz};
}

Eigen::Vector3d forceOf(const msensor::IMUData &imu) {
  return {imu.ax, imu.ay, imu.az};
}

mslam::ImuExtrinsic extrinsic(const Eigen::Vector3d &translation,
                              const Eigen::Vector3d &rotation) {
  mslam::ImuExtrinsic e;
  e.translation = {translation.x(), translation.y(), translation.z()};
  e.rotation = {rotation.x(), rotation.y(), rotation.z()};
  return e;
}

const Eigen::Vector3d kUp(0.0, 0.0, mslam::k_gravity_mps2);

} // namespace

TEST(ImuToLidar, AZeroExtrinsicReturnsEverySampleUnchanged) {
  mslam::ImuToLidar converter(mslam::ImuExtrinsic{}, 9.80665);
  for (int k = 0; k < 50; ++k) {
    const auto in = sample(kStartNs + k * kPeriodNs,
                           {0.3 * std::sin(k), -0.7 * std::cos(0.3 * k), 1.1},
                           {0.01 * k, -0.2, 0.98 + 0.001 * k});
    const auto out = converter.convert(in);
    EXPECT_EQ(out.header.timestamp, in.header.timestamp);
    EXPECT_EQ(out.header.sequence_number, in.header.sequence_number);
    EXPECT_EQ(out.gx, in.gx) << k;
    EXPECT_EQ(out.gy, in.gy) << k;
    EXPECT_EQ(out.gz, in.gz) << k;
    EXPECT_EQ(out.ax, in.ax) << k;
    EXPECT_EQ(out.ay, in.ay) << k;
    EXPECT_EQ(out.az, in.az) << k;
  }
}

TEST(ImuToLidar, ARotationOnlyExtrinsicRotatesGyroAndForce) {
  // The IMU's x axis is the LiDAR's y axis (yaw 90 deg).
  mslam::ImuToLidar converter(
      extrinsic(Eigen::Vector3d::Zero(), {0.0, 0.0, M_PI / 2.0}), 1.0);
  const auto first =
      converter.convert(sample(kStartNs, {1.0, 0.0, 0.0}, {2.0, 0.0, 9.0}));
  EXPECT_LT((gyroOf(first) - Eigen::Vector3d(0.0, 1.0, 0.0)).norm(), 1e-6);
  EXPECT_LT((forceOf(first) - Eigen::Vector3d(0.0, 2.0, 9.0)).norm(), 1e-6);
  // A changing gyro adds nothing without a lever arm.
  const auto second = converter.convert(
      sample(kStartNs + kPeriodNs, {0.0, 0.0, 3.0}, {2.0, 0.0, 9.0}));
  EXPECT_LT((gyroOf(second) - Eigen::Vector3d(0.0, 0.0, 3.0)).norm(), 1e-6);
  EXPECT_LT((forceOf(second) - Eigen::Vector3d(0.0, 2.0, 9.0)).norm(), 1e-6);
}

// The LiDAR is at rest at the origin and spins about its own z axis (vertical)
// at a constant rate; the IMU, 1 m along x, moves on a circle and measures the
// centripetal acceleration -|w|^2 r on top of gravity. At the LiDAR origin only
// gravity is left.
TEST(ImuToLidar, RemovesTheCentripetalAccelerationOfASpin) {
  const Eigen::Vector3d r(1.0, 0.0, 0.0);
  const Eigen::Vector3d omega(0.0, 0.0, 2.0);
  mslam::ImuToLidar converter(extrinsic(r, Eigen::Vector3d::Zero()), 1.0);
  const Eigen::Vector3d measured = kUp + omega.cross(omega.cross(r));
  ASSERT_LT((measured - Eigen::Vector3d(-4.0, 0.0, kUp.z())).norm(), 1e-12);
  for (int k = 0; k < 5; ++k) {
    const auto out =
        converter.convert(sample(kStartNs + k * kPeriodNs, omega, measured));
    EXPECT_LT((forceOf(out) - kUp).norm(), 1e-5) << k;
    EXPECT_LT((gyroOf(out) - omega).norm(), 1e-6) << k;
  }
}

// A constant angular acceleration alpha about z: the IMU also measures the
// tangential acceleration alpha x r. The backward difference of a linear gyro
// is exact, so every sample but the first comes out as gravity alone; the
// first has no previous sample and keeps the tangential part.
TEST(ImuToLidar, RemovesTheTangentialAccelerationFromTheGyroDifference) {
  const Eigen::Vector3d r(1.0, 0.0, 0.0);
  const double alpha = 4.0; // rad/s^2
  mslam::ImuToLidar converter(extrinsic(r, Eigen::Vector3d::Zero()), 1.0);
  for (int k = 0; k < 20; ++k) {
    const double t = 1e-9 * static_cast<double>(k * kPeriodNs);
    const Eigen::Vector3d omega(0.0, 0.0, 0.5 + alpha * t);
    const Eigen::Vector3d omega_dot(0.0, 0.0, alpha);
    const Eigen::Vector3d measured =
        kUp + omega_dot.cross(r) + omega.cross(omega.cross(r));
    const auto out =
        converter.convert(sample(kStartNs + k * kPeriodNs, omega, measured));
    const Eigen::Vector3d expected = k == 0 ? kUp + omega_dot.cross(r) : kUp;
    EXPECT_LT((forceOf(out) - expected).norm(), 5e-5) << k;
  }
}

// A rigid body with rotation, angular acceleration and translation, an IMU
// both rotated and offset from the LiDAR: the converted samples are the
// specific force and rate of the LiDAR origin in LiDAR axes, to the error of
// the backward difference (here below 1e-3 m/s^2), and in the sensor's units.
// Leaving the lever arm out, or applying it with the wrong sign, misses by far
// more.
TEST(ImuToLidar, GivesTheLidarOriginsSpecificForceForARigidMotion) {
  const double scale = 9.80665; // samples in g, as the Mid-360's
  const Eigen::Vector3d r(0.3, -0.2, 0.1);
  const Eigen::Vector3d rpy(0.3, -0.2, 0.5);
  const Eigen::Matrix3d R_LI = mslam::eulerToRotation(rpy);
  mslam::ImuToLidar converter(extrinsic(r, rpy), scale);
  mslam::ImuToLidar rotation_only(extrinsic(Eigen::Vector3d::Zero(), rpy),
                                  scale);

  // The LiDAR turns about the world's vertical, theta = 0.5 a t^2 + b sin(t),
  // and moves along p(t) = (sin t, 0.5 t^2, 0).
  const double a = 3.0;
  const double b = 0.4;
  const Eigen::Vector3d g_world(0.0, 0.0, -mslam::k_gravity_mps2);
  double worst = 0.0;
  double worst_unconverted = 0.0;
  for (int k = 0; k < 200; ++k) {
    const double t = 1e-9 * static_cast<double>(k * kPeriodNs);
    const double theta = 0.5 * a * t * t + b * std::sin(t);
    const double theta_dot = a * t + b * std::cos(t);
    const double theta_ddot = a - b * std::sin(t);
    const Eigen::Matrix3d R_wL =
        Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Vector3d p_ddot(-std::sin(t), 1.0, 0.0);
    const Eigen::Vector3d omega_L(0.0, 0.0, theta_dot);
    const Eigen::Vector3d omega_dot_L(0.0, 0.0, theta_ddot);

    const Eigen::Vector3d f_L = R_wL.transpose() * (p_ddot - g_world);
    const Eigen::Vector3d f_at_imu_L =
        f_L + omega_dot_L.cross(r) + omega_L.cross(omega_L.cross(r));
    const auto in = sample(kStartNs + k * kPeriodNs, R_LI.transpose() * omega_L,
                           R_LI.transpose() * f_at_imu_L / scale);

    const auto out = converter.convert(in);
    const auto unconverted = rotation_only.convert(in);
    EXPECT_LT((gyroOf(out) - omega_L).norm(), 1e-5) << k;
    if (k > 0) {
      worst = std::max(worst, (scale * forceOf(out) - f_L).norm());
      worst_unconverted = std::max(worst_unconverted,
                                   (scale * forceOf(unconverted) - f_L).norm());
    }
  }
  EXPECT_LT(worst, 1e-3);
  EXPECT_GT(worst_unconverted, 0.5);
}

TEST(ImuToLidar, ResetDropsTheTangentialTermOfTheNextSample) {
  const Eigen::Vector3d r(1.0, 0.0, 0.0);
  mslam::ImuToLidar converter(extrinsic(r, Eigen::Vector3d::Zero()), 1.0);
  converter.convert(sample(kStartNs, {0.0, 0.0, 0.0}, kUp));
  // 0.01 rad/s more in 5 ms: 2 rad/s^2, 2 m/s^2 along y at 1 m.
  const auto with_previous =
      converter.convert(sample(kStartNs + kPeriodNs, {0.0, 0.0, 0.01}, kUp));
  EXPECT_NEAR(with_previous.ay, -2.0, 1e-4);

  converter.reset();
  converter.convert(sample(kStartNs + 2 * kPeriodNs, {0.0, 0.0, 0.0}, kUp));
  converter.reset();
  const auto after_reset = converter.convert(
      sample(kStartNs + 3 * kPeriodNs, {0.0, 0.0, 0.01}, kUp));
  EXPECT_NEAR(after_reset.ay, 0.0, 1e-6);
}

TEST(ImuToLidar, AGapOrAStampThatDoesNotAdvanceHasNoTangentialTerm) {
  const Eigen::Vector3d r(1.0, 0.0, 0.0);
  mslam::ImuToLidar converter(extrinsic(r, Eigen::Vector3d::Zero()), 1.0);
  converter.convert(sample(kStartNs, {0.0, 0.0, 0.0}, kUp));
  // Exactly the longest gap: still differenced.
  const auto at_limit = converter.convert(
      sample(kStartNs + mslam::ImuToLidar::kMaxDifferenceGapNs,
             {0.0, 0.0, 0.05}, kUp));
  EXPECT_NEAR(at_limit.ay, -1.0, 1e-4);
  // One nanosecond longer: not.
  const auto after_gap = converter.convert(
      sample(kStartNs + 2 * mslam::ImuToLidar::kMaxDifferenceGapNs + 1,
             {0.0, 0.0, 0.1}, kUp));
  EXPECT_NEAR(after_gap.ay, 0.0, 1e-6);
  // A repeated stamp: not either.
  const auto repeated = converter.convert(
      sample(kStartNs + 2 * mslam::ImuToLidar::kMaxDifferenceGapNs + 1,
             {0.0, 0.0, 0.2}, kUp));
  EXPECT_NEAR(repeated.ay, 0.0, 1e-6);
  // An older stamp: not either.
  const auto older = converter.convert(
      sample(kStartNs + 2 * mslam::ImuToLidar::kMaxDifferenceGapNs,
             {0.0, 0.0, 0.3}, kUp));
  EXPECT_NEAR(older.ay, 0.0, 1e-6);
}

TEST(ImuToLidar, RejectsABadScaleOrANonFiniteExtrinsic) {
  EXPECT_THROW(mslam::ImuToLidar(mslam::ImuExtrinsic{}, 0.0),
               std::invalid_argument);
  EXPECT_THROW(mslam::ImuToLidar(mslam::ImuExtrinsic{}, -1.0),
               std::invalid_argument);
  EXPECT_THROW(mslam::ImuToLidar(mslam::ImuExtrinsic{}, std::nan("")),
               std::invalid_argument);
  mslam::ImuExtrinsic bad;
  bad.translation[1] = std::numeric_limits<double>::infinity();
  EXPECT_THROW(mslam::ImuToLidar(bad, 1.0), std::invalid_argument);
  bad = {};
  bad.rotation[2] = std::nan("");
  EXPECT_THROW(mslam::ImuToLidar(bad, 1.0), std::invalid_argument);
}

TEST(ImuToLidar, MakeReturnsNoneWithoutAnExtrinsic) {
  EXPECT_FALSE(mslam::makeImuToLidar(std::nullopt, 1.0).has_value());
  EXPECT_TRUE(mslam::makeImuToLidar(mslam::ImuExtrinsic{}, 1.0).has_value());
}
