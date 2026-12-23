#include "mslam/slam/ImuMath.hh"
#include "mslam/slam/Transform.hh"
#include <algorithm>
#include <cmath>
#include <gtest/gtest.h>
#include <limits>

namespace mslam {
namespace {

msensor::IMUData makeAccel(double ax, double ay, double az) {
  msensor::IMUData data{};
  data.ax = ax;
  data.ay = ay;
  data.az = az;
  return data;
}

TEST(ImuMathTest, LevelGravityGivesZeroRollPitch) {
  const auto roll_pitch =
      estimateGravityAlignedRollPitch(makeAccel(0.0, 0.0, k_gravity_mps2));
  ASSERT_TRUE(roll_pitch.has_value());
  EXPECT_NEAR(roll_pitch->x(), 0.0, 1e-5);
  EXPECT_NEAR(roll_pitch->y(), 0.0, 1e-5);
}

TEST(ImuMathTest, TiltedGravityGivesRollAndPitch) {
  const double angle = 0.3;
  const auto roll = estimateGravityAlignedRollPitch(
      makeAccel(0.0, std::sin(angle), std::cos(angle)));
  ASSERT_TRUE(roll.has_value());
  EXPECT_NEAR(roll->x(), angle, 1e-5);
  EXPECT_NEAR(roll->y(), 0.0, 1e-5);

  const auto pitch = estimateGravityAlignedRollPitch(
      makeAccel(-std::sin(angle), 0.0, std::cos(angle)));
  ASSERT_TRUE(pitch.has_value());
  EXPECT_NEAR(pitch->x(), 0.0, 1e-5);
  EXPECT_NEAR(pitch->y(), angle, 1e-5);
}

TEST(ImuMathTest, RejectsDegenerateAcceleration) {
  EXPECT_FALSE(
      estimateGravityAlignedRollPitch(makeAccel(0.0, 0.0, 0.0)).has_value());
  EXPECT_FALSE(
      estimateGravityAlignedRollPitch(makeAccel(NAN, 0.0, k_gravity_mps2))
          .has_value());
}

TEST(ImuMathTest, GravityIsRemovedWhenLevel) {
  const auto world = gravityCompensatedWorldAcceleration(
      eulerToRotation(Eigen::Vector3d::Zero()),
      makeAccel(0.0, 0.0, k_gravity_mps2), 1.0);
  EXPECT_NEAR(world.norm(), 0.0, 1e-5);
}

TEST(ImuMathTest, AccelerationScaleIsApplied) {
  // A unit-g sensor scaled to m/s^2 should also cancel gravity.
  const auto world = gravityCompensatedWorldAcceleration(
      eulerToRotation(Eigen::Vector3d::Zero()), makeAccel(0.0, 0.0, 1.0),
      k_gravity_mps2);
  EXPECT_NEAR(world.norm(), 0.0, 1e-5);
}

TEST(ImuMathTest, AccelerationIsRotatedIntoWorldFrame) {
  // Yaw by 90 degrees maps body +x to world +y.
  const auto world = gravityCompensatedWorldAcceleration(
      eulerToRotation(Eigen::Vector3d(0.0, 0.0, M_PI / 2.0)),
      makeAccel(1.0, 0.0, k_gravity_mps2), 1.0);
  EXPECT_NEAR(world.x(), 0.0, 1e-5);
  EXPECT_NEAR(world.y(), 1.0, 1e-5);
  EXPECT_NEAR(world.z(), 0.0, 1e-5);
}

// R = Rz(heading) * Ry(theta) * Rx(phi): gravity and heading both exact, at any
// tilt and heading (heading 90 deg and a 20/20 deg tilt included), where the
// naive composition (accelerometer roll and pitch plus the heading as the
// Euler yaw) is off by degrees.
class HeadingAndGravity
    : public ::testing::TestWithParam<std::tuple<double, double, double>> {};

TEST_P(HeadingAndGravity, GravityAndHeadingAreExact) {
  const auto [roll, pitch, heading] = GetParam();
  // The specific force of a sensor at rest tilted by roll and pitch at yaw 0.
  const Eigen::Vector3d force =
      9.80665 * eulerToRotation({roll, pitch, 0.0}).transpose().col(2);

  const auto rotation = rotationFromHeadingAndGravity(heading, force);
  ASSERT_TRUE(rotation.has_value());
  EXPECT_NEAR(
      ((*rotation).transpose() * Eigen::Vector3d::UnitZ() - force.normalized())
          .norm(),
      0.0, 1e-12);
  EXPECT_NEAR(headingOf(*rotation), heading, 1e-12);
  EXPECT_NEAR(
      ((*rotation) * (*rotation).transpose() - Eigen::Matrix3d::Identity())
          .norm(),
      0.0, 1e-12);
  EXPECT_NEAR((*rotation).determinant(), 1.0, 1e-12);

  // Through mslam's Euler angles and back: still the same rotation.
  const Eigen::Matrix3d round_trip =
      eulerToRotation(rotationToEuler(*rotation));
  EXPECT_NEAR((round_trip - *rotation).norm(), 0.0, 1e-12);
}

INSTANTIATE_TEST_SUITE_P(Tilts, HeadingAndGravity,
                         ::testing::Values(std::tuple{0.0, 0.0, 0.0},
                                           std::tuple{0.0, 0.0, 1.0},
                                           std::tuple{0.1, -0.05, 0.7},
                                           std::tuple{0.35, 0.35, M_PI / 2.0},
                                           std::tuple{-0.35, 0.35, M_PI / 2.0},
                                           std::tuple{0.2, -0.6, -2.5},
                                           std::tuple{-0.8, 0.3, 3.0},
                                           std::tuple{0.5, 0.0, -M_PI / 2.0}));

TEST(ImuMathTest, NaiveEulerYawWithAccelerometerRollPitchTiltsGravity) {
  // What the helper replaces: roll and pitch from the accelerometer and the
  // heading written into the Euler yaw. At a 90 deg heading and a 20/20 deg
  // tilt gravity ends up tens of degrees off (documentation, not behaviour).
  constexpr double k_tilt = 0.35;
  const Eigen::Vector3d force =
      eulerToRotation({k_tilt, k_tilt, 0.0}).transpose().col(2);
  const auto roll_pitch = estimateGravityAlignedRollPitch(
      makeAccel(force.x(), force.y(), force.z()));
  ASSERT_TRUE(roll_pitch.has_value());

  const Eigen::Matrix3d naive =
      eulerToRotation({roll_pitch->x(), roll_pitch->y(), M_PI / 2.0});
  const double naive_error_deg =
      std::acos(std::clamp((naive.transpose() * Eigen::Vector3d::UnitZ())
                               .dot(force.normalized()),
                           -1.0, 1.0)) *
      180.0 / M_PI;
  EXPECT_GT(naive_error_deg, 10.0);

  const auto exact = rotationFromHeadingAndGravity(M_PI / 2.0, force);
  ASSERT_TRUE(exact.has_value());
  EXPECT_NEAR(
      ((*exact).transpose() * Eigen::Vector3d::UnitZ() - force.normalized())
          .norm(),
      0.0, 1e-12);
}

TEST(ImuMathTest, HeadingIsNotTheEulerYaw) {
  const Eigen::Vector3d force =
      eulerToRotation({0.35, 0.35, 0.0}).transpose().col(2);
  const auto rotation = rotationFromHeadingAndGravity(0.5, force);
  ASSERT_TRUE(rotation.has_value());
  EXPECT_NEAR(headingOf(*rotation), 0.5, 1e-12);
  EXPECT_GT(std::abs(rotationToEuler(*rotation).z() - 0.5), 1e-2);
}

TEST(ImuMathTest, HeadingOfAYawOnlyRotation) {
  EXPECT_NEAR(headingOf(eulerToRotation({0.0, 0.0, 0.8})), 0.8, 1e-15);
  EXPECT_NEAR(headingOf(Eigen::Matrix3d::Identity()), 0.0, 0.0);
}

// The specific force of a sensor whose x axis points elevation_rad above the
// horizon (the world z component of the x axis is R(2,0) = f_x / |f|). The
// refused band is within 5 deg of vertical, i.e. |elevation| above 85 deg.
Eigen::Vector3d forceForXAxisElevation(double elevation_rad) {
  return {std::sin(elevation_rad), 0.0, std::cos(elevation_rad)};
}

TEST(ImuMathTest, RefusesAHeadingWhenTheXAxisIsNearlyVertical) {
  constexpr double k_deg = M_PI / 180.0;
  for (const double elevation : {90.0, 89.0, 86.0, 85.1, -90.0, -87.0}) {
    EXPECT_FALSE(rotationFromHeadingAndGravity(
                     0.3, forceForXAxisElevation(elevation * k_deg))
                     .has_value())
        << elevation << " deg";
  }
  // Also with the force along the x axis only.
  EXPECT_FALSE(rotationFromHeadingAndGravity(0.0, {9.8, 0.0, 0.0}).has_value());
}

TEST(ImuMathTest, AcceptsAHeadingJustOutsideTheVerticalBand) {
  constexpr double k_deg = M_PI / 180.0;
  for (const double elevation : {84.9, 80.0, -84.9, 60.0}) {
    const Eigen::Vector3d force = forceForXAxisElevation(elevation * k_deg);
    const auto rotation = rotationFromHeadingAndGravity(-1.2, force);
    ASSERT_TRUE(rotation.has_value()) << elevation << " deg";
    EXPECT_NEAR(headingOf(*rotation), -1.2, 1e-9);
    EXPECT_NEAR(
        ((*rotation).transpose() * Eigen::Vector3d::UnitZ() - force).norm(),
        0.0, 1e-12);
  }
}

TEST(ImuMathTest, RefusesAZeroOrNonFiniteForceOrHeading) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(
      rotationFromHeadingAndGravity(0.0, Eigen::Vector3d::Zero()).has_value());
  EXPECT_FALSE(
      rotationFromHeadingAndGravity(0.0, {0.0, 0.0, 1e-4}).has_value());
  EXPECT_FALSE(rotationFromHeadingAndGravity(0.0, {nan, 0.0, 9.8}).has_value());
  EXPECT_FALSE(rotationFromHeadingAndGravity(0.0, {0.0, inf, 9.8}).has_value());
  EXPECT_FALSE(rotationFromHeadingAndGravity(nan, {0.0, 0.0, 9.8}).has_value());
  EXPECT_FALSE(rotationFromHeadingAndGravity(inf, {0.0, 0.0, 9.8}).has_value());
  // A small but real force (in g) is accepted.
  EXPECT_TRUE(rotationFromHeadingAndGravity(0.0, {0.0, 0.0, 1.0}).has_value());
}

} // namespace
} // namespace mslam
