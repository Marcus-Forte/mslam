// RegistrationConfidence (docs/arch.md, "Confidence"): the LiDAR information
// against central differences, the IMU factor's against NumericalCostCentral,
// the shares and redundancies, the localizability of degenerate scenes, the
// sensor-centred reporting far from the origin, a Monte Carlo check of the
// covariance, determinism across thread counts, and Slam's three paths.

#include "LegacyConfidence.hh"
#include "SyntheticScene.hh"

#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/ConfidenceMonitor.hh"
#include "mslam/slam/CorrespondenceFinder.hh"
#include "mslam/slam/ImuPreintegration.hh"
#include "mslam/slam/SE3.hh"
#include "mslam/slam/SE3Manifold.hh"
#include "mslam/slam/Slam.hh"
#include "mslam/slam/Transform.hh"
#include "mslam/slam/registration/IcpWorkspace.hh"
#include "mslam/slam/registration/ImuPreintegrationFactor.hh"
#include "mslam/slam/registration/ImuRegistration.hh"
#include "mslam/slam/registration/PointDistance.hh"
#include "mslam/slam/registration/PointToPlaneRegistration.hh"
#include "mslam/slam/registration/RegistrationConfidence.hh"
#include "mslam/utils/Parallel.hh"

#include "moptim/NumericalCostCentral.hh"

#include <cmath>
#include <gtest/gtest.h>
#include <iostream>
#include <random>
#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>
#include <sstream>
#include <stdexcept>
#include <tuple>

namespace {

using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Factor = mslam::ImuPreintegrationFactor;

std::shared_ptr<spdlog::logger> silentLogger() {
  auto logger = spdlog::default_logger();
  logger->set_level(spdlog::level::off);
  return logger;
}

Eigen::Matrix3d skew(const Eigen::Vector3d &v) {
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return m;
}

double relativeError(const Eigen::MatrixXd &a, const Eigen::MatrixXd &b) {
  return (a - b).norm() / std::max(b.norm(), 1e-300);
}

/// Traces of the rho and omega blocks of the left-increment covariance.
double translationTrace(const mslam::RegistrationConfidence &c) {
  return c.pose_covariance.topLeftCorner<3, 3>().trace();
}
double rotationTrace(const mslam::RegistrationConfidence &c) {
  return c.pose_covariance.bottomRightCorner<3, 3>().trace();
}

/// Random points on the rectangle {origin + u * a + v * b, u, v in [0, 1]}.
void addPlane(mslam::PointCloud &cloud, std::mt19937 &rng, int count,
              const Eigen::Vector3f &origin, const Eigen::Vector3f &a,
              const Eigen::Vector3f &b) {
  std::uniform_real_distribution<float> unit(0.0F, 1.0F);
  for (int i = 0; i < count; ++i) {
    const Eigen::Vector3f p = origin + unit(rng) * a + unit(rng) * b;
    cloud.emplace_back(p.x(), p.y(), p.z(), 100.0F);
  }
}

/// A floor (z = -1) only.
mslam::PointCloud sampleFloor(int count, unsigned seed, float extent) {
  std::mt19937 rng(seed);
  mslam::PointCloud cloud;
  addPlane(cloud, rng, count, {-extent, -extent, -1.0F},
           {2.0F * extent, 0.0F, 0.0F}, {0.0F, 2.0F * extent, 0.0F});
  return cloud;
}

/// A corridor along x: the floor z = -1 (|y| <= 1), the walls y = -1.5 and
/// y = 1.5 (z in [-0.5, 1.5]). The planes stay 0.5 m apart, so no map normal
/// mixes two of them.
mslam::PointCloud sampleCorridor(int count, unsigned seed, float extent) {
  std::mt19937 rng(seed);
  mslam::PointCloud cloud;
  const Eigen::Vector3f along(2.0F * extent, 0.0F, 0.0F);
  addPlane(cloud, rng, count, {-extent, -1.0F, -1.0F}, along,
           {0.0F, 2.0F, 0.0F});
  addPlane(cloud, rng, count, {-extent, -1.5F, -0.5F}, along,
           {0.0F, 0.0F, 2.0F});
  addPlane(cloud, rng, count, {-extent, 1.5F, -0.5F}, along,
           {0.0F, 0.0F, 2.0F});
  return cloud;
}

/// The normal of the plane a sampleSeparatedRoom() point lies on.
Eigen::Vector3d separatedRoomNormal(const mslam::Point &p) {
  if (p.x == 3.0F) {
    return Eigen::Vector3d::UnitX();
  }
  if (p.y == 3.0F) {
    return Eigen::Vector3d::UnitY();
  }
  return Eigen::Vector3d::UnitZ();
}

/// Moves each point of a sampleSeparatedRoom() cloud along its plane's normal
/// by a Gaussian of @p sigma (m).
void addNormalNoise(mslam::PointCloud &cloud, double sigma, std::mt19937 &rng) {
  std::normal_distribution<double> noise(0.0, sigma);
  for (auto &p : cloud) {
    const Eigen::Vector3d moved =
        Eigen::Vector3d(p.x, p.y, p.z) + noise(rng) * separatedRoomNormal(p);
    p.x = static_cast<float>(moved.x());
    p.y = static_cast<float>(moved.y());
    p.z = static_cast<float>(moved.z());
  }
}

/// Three planes that do not meet near the samples (no mixed normals): the
/// floor z = -1 (|x|, |y| <= 2), the walls x = 3 and y = 3 (the other
/// coordinate within 2, z in [-0.5, 1.5]).
mslam::PointCloud sampleSeparatedRoom(int count, unsigned seed) {
  std::mt19937 rng(seed);
  mslam::PointCloud cloud;
  addPlane(cloud, rng, count, {-2.0F, -2.0F, -1.0F}, {4.0F, 0.0F, 0.0F},
           {0.0F, 4.0F, 0.0F});
  addPlane(cloud, rng, count, {3.0F, -2.0F, -0.5F}, {0.0F, 4.0F, 0.0F},
           {0.0F, 0.0F, 2.0F});
  addPlane(cloud, rng, count, {-2.0F, 3.0F, -0.5F}, {4.0F, 0.0F, 0.0F},
           {0.0F, 0.0F, 2.0F});
  return cloud;
}

mslam::PointToPlaneRegistration makeRegistration(
    std::shared_ptr<const mslam::ParallelExecutor> executor = nullptr) {
  return mslam::PointToPlaneRegistration(
      10, 5, 0.3F, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>(executor), executor);
}

mslam::RegistrationConfidence
alignedConfidence(const mslam::PointCloud &map_cloud,
                  const mslam::PointCloud &scan) {
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(map_cloud);
  auto registration = makeRegistration();
  registration.Align(mslam::SlamState{}, map, scan);
  return registration.lastConfidence();
}

/// Element-wise bit equality of two confidences.
void expectSameConfidence(const mslam::RegistrationConfidence &a,
                          const mslam::RegistrationConfidence &b) {
  EXPECT_EQ(a.valid, b.valid);
  EXPECT_EQ(a.degenerate, b.degenerate);
  EXPECT_EQ(a.rank, b.rank);
  ASSERT_EQ(a.groups.size(), b.groups.size());
  for (std::size_t k = 0; k < a.groups.size(); ++k) {
    const auto &x = a.groups[k];
    const auto &y = b.groups[k];
    EXPECT_EQ(x.name, y.name);
    EXPECT_EQ(x.residuals, y.residuals);
    EXPECT_EQ(x.chi2, y.chi2);
    EXPECT_EQ(x.share, y.share);
    EXPECT_EQ(x.pose_share, y.pose_share);
    EXPECT_EQ(x.redundancy, y.redundancy);
    EXPECT_EQ(x.consistency, y.consistency);
    EXPECT_TRUE(x.translation_information == y.translation_information);
    EXPECT_TRUE(x.rotation_information == y.rotation_information);
  }
  EXPECT_EQ(a.variance_factor, b.variance_factor);
  EXPECT_TRUE(a.pose_covariance == b.pose_covariance);
  EXPECT_TRUE(a.sensor_covariance == b.sensor_covariance);
  EXPECT_EQ(a.sigma_translation_max, b.sigma_translation_max);
  EXPECT_EQ(a.sigma_rotation_max, b.sigma_rotation_max);
  EXPECT_TRUE(a.translation_information == b.translation_information);
  EXPECT_TRUE(a.rotation_information == b.rotation_information);
  EXPECT_TRUE(a.translation_directions == b.translation_directions);
  EXPECT_TRUE(a.rotation_directions == b.rotation_directions);
}

} // namespace

// H_L of informationAfter() with centre 0 is J^T J of the point-to-plane
// residuals in the left increment of SE3Manifold, as central differences of
// Point3PlaneDistance through the manifold give it; chi2 is what fitAfter()
// reports; a centre gives the sensor-centred step [u, omega] = A [rho, omega].
TEST(IcpWorkspaceInformation, MatchesCentralDifferencesOfThePlaneResiduals) {
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(test::sampleRoom(400.0F, 1));
  mslam::PointCloud scan = test::sampleRoom(100.0F, 2, 2.5F);
  const Eigen::Affine3d guess =
      mslam::toAffine(0.6, -0.4, 0.2, 0.02, -0.01, 0.3);
  mslam::transformCloud(guess.inverse(), scan);

  mslam::IcpWorkspace workspace(
      mslam::IcpParameters{3, 3, 0.3F}, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>());
  workspace.begin(map, scan, guess);
  ASSERT_GT(workspace.findPlaneConstraints(map), 500U);

  // The final pose a round moved to, a little away from the one the
  // constraints were built at.
  const Eigen::Affine3d delta =
      mslam::toAffine(0.01, -0.02, 0.005, 0.003, -0.002, 0.004);
  const Eigen::Affine3d final_pose = delta * guess;
  const mslam::PlaneInformation info = workspace.informationAfter(delta);
  EXPECT_EQ(info.count, workspace.planeOffsets().size());

  const auto manifold = std::make_shared<mslam::SE3Manifold>();
  moptim::NumericalCostCentral<mslam::Point3PlaneDistance, double> numerical(
      workspace.planeInputs().front().data(), workspace.planeOffsets().data(),
      workspace.planeOffsets().size(), 6, 1, manifold,
      mslam::Point3PlaneDistance(guess), 6);
  Eigen::Matrix<double, 12, 1> x;
  mslam::poseToStorage(final_pose, x.data());
  Matrix6d JTJ;
  Eigen::Matrix<double, 6, 1> JTb;
  double cost = 0.0;
  numerical.computeLinearSystem(x.data(), JTJ.data(), JTb.data(), cost);
  EXPECT_LT(relativeError(info.information, JTJ), 1e-6)
      << info.information << "\n vs\n"
      << JTJ;

  const mslam::RegistrationFit fit = workspace.fitAfter(delta);
  EXPECT_NEAR(info.chi2,
              fit.rms_m * fit.rms_m * static_cast<double>(fit.matched),
              1e-12 * info.chi2);

  // Centred on c: H_c = A^-T H A^-1, A^-1 = [[I, [c]x], [0, I]].
  const Eigen::Vector3d centre(0.7, -0.3, 0.25);
  Matrix6d A_inverse = Matrix6d::Identity();
  A_inverse.topRightCorner<3, 3>() = skew(centre);
  const Matrix6d expected =
      A_inverse.transpose() * info.information * A_inverse;
  EXPECT_LT(relativeError(workspace.informationAfter(delta, centre).information,
                          expected),
            1e-12);
}

// The 24 x 24 J^T J of linearizeImuFactor() is the factor's linear system as
// NumericalCostCentral (the factor's test reference) computes it.
TEST(ImuFactorLinearization, MatchesTheNumericalLinearSystem) {
  mslam::ImuPreintegrator preintegrator{mslam::ImuNoiseParams{}};
  for (int i = 0; i < 10; ++i) {
    const double t = 0.005 * i;
    preintegrator.integrate(
        Eigen::Vector3d(0.1 * std::sin(t), 0.2, -0.05 + 0.1 * t),
        Eigen::Vector3d(0.3, -0.2 * std::cos(t), 9.8), 0.005);
  }
  Eigen::Matrix<double, Factor::kInputDim, 1> input;
  Eigen::Matrix<double, Factor::kAmbientDim, 1> x;
  Eigen::Matrix<double, 6, 1> twist_i;
  twist_i << 0.1, -0.2, 0.3, 0.05, -0.1, 0.2;
  Eigen::Matrix<double, 6, 1> twist_j;
  twist_j << 0.15, -0.18, 0.31, 0.06, -0.12, 0.23;
  mslam::poseToStorage(mslam::se3Exp(twist_i), input.data());
  input.tail<9>() << 0.1, 0.2, -0.3, 1e-4, -2e-4, 3e-4, 1e-3, 2e-3, -1e-3;
  mslam::poseToStorage(mslam::se3Exp(twist_j), x.data());
  x.segment<9>(12) << 0.12, 0.19, -0.28, 2e-4, -1e-4, 2e-4, 2e-3, 1e-3, -2e-3;
  x.segment<9>(21) << 0.09, 0.22, -0.31, -1e-4, 3e-4, 5e-4, -1e-3, 3e-3, 2e-3;

  constexpr double kWeight = 0.003;
  const Factor factor(preintegrator, kWeight);
  const mslam::ImuFactorLinearization lin =
      mslam::linearizeImuFactor(factor, x.data(), input.data());

  const Eigen::Matrix<double, Factor::kResidualDim, 1> zeros =
      Eigen::Matrix<double, Factor::kResidualDim, 1>::Zero();
  moptim::NumericalCostCentral<Factor, double> numerical(
      input.data(), zeros.data(), 1, Factor::kInputDim, Factor::kResidualDim,
      Factor::makeManifold(), Factor(preintegrator, kWeight));
  Eigen::Matrix<double, 24, 24> JTJ;
  Eigen::Matrix<double, 24, 1> JTb;
  double cost = 0.0;
  numerical.computeLinearSystem(x.data(), JTJ.data(), JTb.data(), cost);

  const Eigen::Matrix<double, 24, 24> H_I =
      lin.jacobian.topRows<15>().transpose() * lin.jacobian.topRows<15>();
  const Eigen::Matrix<double, 24, 24> H_P =
      lin.jacobian.bottomRows<9>().transpose() * lin.jacobian.bottomRows<9>();
  EXPECT_LT(relativeError(H_I + H_P, JTJ), 1e-6);
  // The prior rows touch v_i, bg_i, ba_i only.
  EXPECT_EQ(lin.jacobian.bottomRows<9>().leftCols<15>().norm(), 0.0);
  Eigen::Matrix<double, 24, 1> residual;
  factor.residual(x.data(), input.data(), nullptr, residual.data());
  EXPECT_TRUE(lin.residual == residual);
}

// A room constrains every direction; a corridor along x leaves x free; a floor
// leaves x, y and the yaw free. The localizability is sensor-centred and in
// the sensor frame.
TEST(RegistrationConfidence, LocalizabilityOfRoomCorridorAndFloor) {
  const auto room = alignedConfidence(sampleSeparatedRoom(4000, 1),
                                      sampleSeparatedRoom(800, 2));
  ASSERT_TRUE(room.valid);
  EXPECT_FALSE(room.degenerate);
  EXPECT_EQ(room.dimension, 6);
  EXPECT_EQ(room.rank, 6);
  EXPECT_GT(room.translationLocalizability(), 0.2);
  EXPECT_GT(room.rotationLocalizability(), 0.1);
  EXPECT_TRUE(std::isfinite(room.sigma_translation_max));
  EXPECT_TRUE(std::isfinite(room.sigma_rotation_max));

  const auto corridor = alignedConfidence(sampleCorridor(3000, 1, 4.0F),
                                          sampleCorridor(600, 2, 3.0F));
  ASSERT_TRUE(corridor.valid);
  EXPECT_LT(corridor.translationLocalizability(), 1e-9);
  EXPECT_GT(corridor.translation_information(1), 0.1);
  EXPECT_NEAR(std::abs(corridor.weakestTranslationAxis().x()), 1.0, 1e-6);
  EXPECT_GT(corridor.rotationLocalizability(), 0.1);
  EXPECT_TRUE(corridor.degenerate);
  EXPECT_EQ(corridor.rank, 5);
  EXPECT_TRUE(std::isinf(corridor.sigma_translation_max));
  EXPECT_NEAR(corridor.sigma_translation_axis.x(), 1.0, 1e-6);
  EXPECT_TRUE(std::isfinite(corridor.sigma_rotation_max));
  // The shares sum to the rank.
  EXPECT_NEAR(corridor.lidar().share, 5.0, 1e-9);

  const auto floor =
      alignedConfidence(sampleFloor(3000, 1, 3.0F), sampleFloor(600, 2, 2.0F));
  ASSERT_TRUE(floor.valid);
  EXPECT_TRUE(floor.degenerate);
  EXPECT_EQ(floor.rank, 3);
  // Two translation directions (x, y) and the yaw are free.
  EXPECT_LT(floor.translation_information(0), 1e-9);
  EXPECT_LT(floor.translation_information(1), 1e-9);
  EXPECT_NEAR(floor.translation_information(2), 1.0, 1e-6);
  EXPECT_NEAR(std::abs(floor.translation_directions(2, 2)), 1.0, 1e-6);
  EXPECT_LT(floor.rotationLocalizability(), 1e-9);
  EXPECT_NEAR(std::abs(floor.rotation_directions(2, 0)), 1.0, 1e-6);
  EXPECT_GT(floor.rotation_information(1), 0.1);
  EXPECT_TRUE(std::isinf(floor.sigma_translation_max));
  EXPECT_TRUE(std::isinf(floor.sigma_rotation_max));
  EXPECT_NEAR(floor.lidar().share, 3.0, 1e-9);
  EXPECT_NEAR(floor.lidar().redundancy,
              static_cast<double>(floor.lidar().residuals) - 3.0, 1e-9);
  EXPECT_TRUE(floor.pose_covariance.allFinite());
}

// The 6-dimensional path: the share is the rank, the redundancy the rest, and
// the LiDAR is consistent with itself.
TEST(RegistrationConfidence, LidarOnlySharesSumToTheTangentDimension) {
  mslam::PointCloud scan = sampleSeparatedRoom(800, 2);
  std::mt19937 rng(3);
  addNormalNoise(scan, 0.005, rng);
  const auto room = alignedConfidence(sampleSeparatedRoom(4000, 1), scan);
  ASSERT_TRUE(room.valid);
  EXPECT_NEAR(room.lidar().share, 6.0, 1e-9);
  EXPECT_NEAR(room.lidar().redundancy,
              static_cast<double>(room.lidar().residuals) - 6.0, 1e-9);
  EXPECT_NEAR(room.lidar().consistency, 1.0, 1e-12);
  EXPECT_EQ(room.groups.size(), 1U);
  EXPECT_EQ(room.group(mslam::kImuGroup), nullptr);
  EXPECT_EQ(room.imuShare(), 0.0);
  EXPECT_NEAR(room.variance_factor, room.lidar().chi2 / room.lidar().redundancy,
              1e-15);
}

// The same scan and map seen 200 m away (and turned): the sensor-centred
// figures stay, the left-increment rho block does not. Built from exact rows
// (doubles), so the comparison is tight.
TEST(RegistrationConfidence, SensorCentredFiguresDoNotDependOnTheOrigin) {
  std::mt19937 rng(7);
  std::normal_distribution<double> gauss(0.0, 1.0);
  // Constraints in the sensor frame: points p, unit normals n, residuals.
  std::vector<Eigen::Vector3d> points, normals;
  std::vector<double> residuals;
  for (int i = 0; i < 300; ++i) {
    points.emplace_back(3.0 * gauss(rng), 3.0 * gauss(rng), gauss(rng));
    normals.push_back(
        Eigen::Vector3d(gauss(rng), gauss(rng), gauss(rng)).normalized());
    residuals.push_back(0.01 * gauss(rng));
  }
  const auto informationAt = [&](const Eigen::Affine3d &pose) {
    mslam::PlaneInformation info;
    const Eigen::Matrix3d R = pose.linear();
    const Eigen::Vector3d t = pose.translation();
    for (std::size_t k = 0; k < points.size(); ++k) {
      const Eigen::Vector3d q = R * points[k] + t;
      const Eigen::Vector3d n = R * normals[k];
      Eigen::Matrix<double, 6, 1> row;
      row << n, (q - t).cross(n);
      info.information += row * row.transpose();
      info.chi2 += residuals[k] * residuals[k];
    }
    info.count = points.size();
    return info;
  };
  const Eigen::Affine3d near = mslam::toAffine(0.5, -0.2, 0.1, 0.01, 0.02, 0.3);
  const Eigen::Affine3d far =
      mslam::toAffine(200.0, -150.0, 30.0, -0.02, 0.01, 2.1);
  const auto a = mslam::lidarConfidence(informationAt(near), near);
  const auto b = mslam::lidarConfidence(informationAt(far), far);
  ASSERT_TRUE(a.valid);
  ASSERT_TRUE(b.valid);
  EXPECT_NEAR(b.sigma_translation_max, a.sigma_translation_max,
              1e-9 * a.sigma_translation_max);
  EXPECT_NEAR(b.sigma_rotation_max, a.sigma_rotation_max,
              1e-9 * a.sigma_rotation_max);
  EXPECT_LT(relativeError(b.sensor_covariance, a.sensor_covariance), 1e-9);
  EXPECT_LT(relativeError(b.translation_information, a.translation_information),
            1e-9);
  EXPECT_LT(relativeError(b.rotation_information, a.rotation_information),
            1e-9);
  EXPECT_LT((b.sigma_translation_axis - a.sigma_translation_axis).norm(), 1e-6);
  // The left-increment covariance carries the lever arm of 250 m.
  EXPECT_GT(translationTrace(b), 100.0 * translationTrace(a));
  // Its rotation block is the same up to the axes.
  EXPECT_NEAR(rotationTrace(b), rotationTrace(a), 1e-9 * rotationTrace(a));
}

// The IMU path's sensor-centred figures do not depend on the origin either:
// the factor's states moved by 200 m give the same confidence.
TEST(RegistrationConfidence, ImuPathFiguresDoNotDependOnTheOrigin) {
  mslam::ImuPreintegrator preintegrator{mslam::ImuNoiseParams{}};
  for (int i = 0; i < 10; ++i) {
    preintegrator.integrate(Eigen::Vector3d(0.01, -0.02, 0.03),
                            Eigen::Vector3d(0.2, -0.1, 9.81), 0.005);
  }
  const Factor factor(preintegrator, 0.003);
  const auto confidenceAt = [&](const Eigen::Vector3d &offset) {
    Eigen::Affine3d pose_i = mslam::toAffine(0.1, 0.2, 0.0, 0.01, 0.0, 0.4);
    Eigen::Affine3d pose_j = mslam::toAffine(0.11, 0.21, 0.0, 0.012, 0.0, 0.41);
    pose_i.translation() += offset;
    pose_j.translation() += offset;
    Eigen::Matrix<double, Factor::kInputDim, 1> input;
    mslam::poseToStorage(pose_i, input.data());
    input.tail<9>() << 0.2, 0.1, 0.0, 1e-4, 0.0, 0.0, 0.0, 0.01, 0.0;
    Eigen::Matrix<double, Factor::kAmbientDim, 1> x;
    mslam::poseToStorage(pose_j, x.data());
    x.segment<9>(12) << 0.21, 0.1, 0.0, 1e-4, 0.0, 0.0, 0.0, 0.01, 0.0;
    x.segment<9>(21) = input.tail<9>();
    // A weak LiDAR term (a floor), sensor-centred, so the IMU carries a part.
    mslam::PlaneInformation lidar;
    lidar.count = 100;
    lidar.chi2 = 100 * 1e-4;
    lidar.information.diagonal() << 1.0, 1.0, 100.0, 50.0, 50.0, 1.0;
    return mslam::imuConfidence(
        lidar, mslam::linearizeImuFactor(factor, x.data(), input.data()),
        pose_j);
  };
  const auto a = confidenceAt(Eigen::Vector3d::Zero());
  const auto b = confidenceAt(Eigen::Vector3d(200.0, -150.0, 30.0));
  ASSERT_TRUE(a.valid);
  ASSERT_TRUE(b.valid);
  EXPECT_EQ(a.dimension, 24);
  EXPECT_EQ(a.rank, 24);
  EXPECT_NEAR(a.lidar().share + a.imuShare(), 24.0, 1e-9);
  EXPECT_NEAR(b.lidar().share, a.lidar().share, 1e-6);
  EXPECT_NEAR(b.imuShare(), a.imuShare(), 1e-6);
  EXPECT_NEAR(b.sigma_translation_max, a.sigma_translation_max,
              1e-6 * a.sigma_translation_max);
  EXPECT_NEAR(b.sigma_rotation_max, a.sigma_rotation_max,
              1e-6 * a.sigma_rotation_max);
  EXPECT_GT(translationTrace(b), 100.0 * translationTrace(a));
}

// The IMU path through ImuRegistration: 24 dimensions, the shares sum to 24
// and the redundancies to the LiDAR residual count; the confidence is
// bit-identical with 4 threads.
TEST(RegistrationConfidence, ImuRegistrationSharesAndThreads) {
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(sampleSeparatedRoom(4000, 1));
  const mslam::PointCloud scan = sampleSeparatedRoom(800, 2);
  mslam::ImuPreintegrator preintegrator{mslam::ImuNoiseParams{}};
  for (int i = 0; i < 10; ++i) {
    preintegrator.integrate(Eigen::Vector3d::Zero(),
                            Eigen::Vector3d(0.0, 0.0, 9.80665), 0.005);
  }
  std::shared_ptr<const mslam::ParallelExecutor> executor;
  if (mslam::ParallelExecutor::available()) {
    executor = std::make_shared<const mslam::ParallelExecutor>(4);
  }
  mslam::ImuRegistration sequential(
      5, 5, 0.3F, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>());
  mslam::ImuRegistration parallel(
      5, 5, 0.3F, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>(executor), executor);
  EXPECT_FALSE(sequential.lastConfidence().valid);
  sequential.Align(mslam::SlamState{}, map, scan, mslam::SlamState{},
                   preintegrator);
  parallel.Align(mslam::SlamState{}, map, scan, mslam::SlamState{},
                 preintegrator);
  const auto &c = sequential.lastConfidence();
  ASSERT_TRUE(c.valid);
  EXPECT_EQ(c.dimension, 24);
  EXPECT_EQ(c.lidar().residuals, sequential.lastFit().matched);
  ASSERT_EQ(c.groups.size(), 3U);
  const auto &imu = *c.group(mslam::kImuGroup);
  const auto &prior = *c.group(mslam::kImuPriorGroup);
  EXPECT_EQ(imu.residuals, 15U);
  EXPECT_EQ(prior.residuals, 9U);
  EXPECT_NEAR(c.lidar().share + imu.share + prior.share, 24.0, 1e-8);
  EXPECT_NEAR(c.lidar().redundancy + imu.redundancy + prior.redundancy,
              static_cast<double>(c.lidar().residuals), 1e-8);
  EXPECT_GT(c.lidar().share, 3.0);
  EXPECT_LE(c.lidar().share, 6.0 + 1e-9);
  EXPECT_GT(c.sigma_translation_max, 0.0);
  EXPECT_TRUE(std::isfinite(c.sigma_translation_max));
  expectSameConfidence(parallel.lastConfidence(), c);
}

TEST(RegistrationConfidence, PointToPlaneIsBitIdenticalWithFourThreads) {
  if (!mslam::ParallelExecutor::available()) {
    GTEST_SKIP() << "built without TBB";
  }
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(test::sampleRoom(400.0F, 1));
  mslam::PointCloud scan = test::sampleRoom(150.0F, 2, 2.5F);
  mslam::transformCloud(
      mslam::toAffine(0.04, -0.02, 0.01, 0, 0, 0.02).inverse(), scan);
  auto sequential = makeRegistration();
  auto parallel =
      makeRegistration(std::make_shared<const mslam::ParallelExecutor>(4));
  sequential.Align(mslam::SlamState{}, map, scan);
  parallel.Align(mslam::SlamState{}, map, scan);
  ASSERT_TRUE(sequential.lastConfidence().valid);
  expectSameConfidence(parallel.lastConfidence(), sequential.lastConfidence());
}

// No constraints, no confidence (as no fit).
TEST(RegistrationConfidence, InvalidWithoutConstraints) {
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(test::sampleRoom(400.0F, 1));
  mslam::PointCloud far_scan;
  far_scan.emplace_back(100.0F, 100.0F, 100.0F, 1.0F);
  auto registration = makeRegistration();
  registration.Align(mslam::SlamState{}, map, far_scan);
  EXPECT_FALSE(registration.lastFit().valid);
  EXPECT_FALSE(registration.lastConfidence().valid);
}

// Independent Gaussian noise along the surface normal on a scene of three
// separate planes: the sample covariance of the registered pose over many noisy
// scans is about the mean reported covariance, sigma0 is about the noise, and
// the LiDAR, alone here, is consistent with itself. (Range noise, along the
// ray, has a variance sigma^2 cos^2 of the incidence along the normal, which
// differs from point to point; sigma0^2 H^-1 assumes one variance and then
// over-reports the floor's z by about 2.3 times in this scene.)
TEST(RegistrationConfidence, MonteCarloCovarianceMatchesTheSampleCovariance) {
  constexpr int kTrials = 150;
  constexpr double kSigma = 0.01; // m
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(sampleSeparatedRoom(12000, 1));
  const mslam::PointCloud clean = sampleSeparatedRoom(500, 2);
  auto registration = makeRegistration();
  std::mt19937 rng(11);

  std::vector<Eigen::Matrix<double, 6, 1>> errors;
  Matrix6d mean_covariance = Matrix6d::Zero();
  double mean_variance_factor = 0.0;
  for (int trial = 0; trial < kTrials; ++trial) {
    mslam::PointCloud scan = clean;
    addNormalNoise(scan, kSigma, rng);
    const auto state = registration.Align(mslam::SlamState{}, map, scan);
    const auto &c = registration.lastConfidence();
    ASSERT_TRUE(c.valid);
    EXPECT_NEAR(c.lidar().consistency, 1.0, 1e-12);
    errors.push_back(mslam::se3Log(mslam::toAffine(state)));
    mean_covariance += c.pose_covariance;
    mean_variance_factor += c.variance_factor;
  }
  mean_covariance /= kTrials;
  mean_variance_factor /= kTrials;

  Eigen::Matrix<double, 6, 1> mean = Eigen::Matrix<double, 6, 1>::Zero();
  for (const auto &e : errors) {
    mean += e;
  }
  mean /= kTrials;
  Matrix6d sample = Matrix6d::Zero();
  for (const auto &e : errors) {
    sample += (e - mean) * (e - mean).transpose();
  }
  sample /= kTrials - 1;

  EXPECT_NEAR(std::sqrt(mean_variance_factor), kSigma, 0.05 * kSigma);
  // A variance estimated from 150 samples has a relative standard error of
  // about 0.12.
  for (int i = 0; i < 6; ++i) {
    const double ratio = sample(i, i) / mean_covariance(i, i);
    EXPECT_GT(ratio, 0.6) << "axis " << i;
    EXPECT_LT(ratio, 1.5) << "axis " << i;
  }
}

// The adjoint that moves a left-increment covariance into another frame:
// T exp(d) X = exp(Ad d) T X, checked column by column with central differences
// of se3Log(T exp(h e_j) X (T X)^-1) / h, and the covariance it gives.
TEST(RegistrationConfidence, TheAdjointMatchesANumericalPerturbation) {
  const Eigen::Affine3d T = mslam::toAffine(3.0, -2.0, 0.5, 0.1, -0.2, 1.3);
  const Eigen::Affine3d X = mslam::toAffine(-1.0, 4.0, 0.2, 0.05, 0.02, -0.7);
  const Eigen::Affine3d TX = T * X;
  constexpr double h = 1e-6;
  Matrix6d numerical;
  for (int j = 0; j < 6; ++j) {
    Eigen::Matrix<double, 6, 1> d = Eigen::Matrix<double, 6, 1>::Zero();
    d(j) = h;
    const Eigen::Affine3d plus = T * mslam::se3Exp(d) * X;
    const Eigen::Affine3d minus = T * mslam::se3Exp(-d) * X;
    numerical.col(j) = (mslam::se3Log(Eigen::Affine3d(plus * TX.inverse())) -
                        mslam::se3Log(Eigen::Affine3d(minus * TX.inverse()))) /
                       (2.0 * h);
  }
  const Matrix6d adjoint = mslam::leftIncrementAdjoint(T);
  EXPECT_LT((adjoint - numerical).cwiseAbs().maxCoeff(), 1e-6)
      << adjoint << "\n vs\n"
      << numerical;

  Matrix6d P = Matrix6d::Zero();
  P.diagonal() << 1e-6, 4e-6, 9e-6, 1e-8, 2e-8, 3e-8;
  P(0, 4) = P(4, 0) = 1e-7;
  const Matrix6d expected = numerical * P * numerical.transpose();
  EXPECT_LT(relativeError(mslam::transformPoseCovariance(T, P), expected),
            1e-6);
  // The identity changes nothing.
  EXPECT_TRUE(mslam::transformPoseCovariance(Eigen::Affine3d::Identity(), P) ==
              P);
}

// ---------------------------------------------------------------------------
// Groups: the generic confidence() against the fixed L / I / P implementation
// of commit 4cd226f (LegacyConfidence.hh), an extra sensor, fromResiduals().

namespace {

/// Largest |a - b| over |b| (or over 1 where b is below it).
double relativeDifference(const Eigen::MatrixXd &a, const Eigen::MatrixXd &b) {
  return ((a - b).array().abs() / b.array().abs().max(1e-300))
      .min((a - b).array().abs())
      .maxCoeff();
}

struct Worst {
  double value = 0.0;
  std::string what;
  void note(double difference, const std::string &name) {
    if (difference > value) {
      value = difference;
      what = name;
    }
  }
};

/// The largest relative difference between the two implementations' figures.
Worst compareWithLegacy(const mslam::RegistrationConfidence &now,
                        const legacy::Confidence &old) {
  EXPECT_EQ(now.valid, old.valid);
  EXPECT_EQ(now.degenerate, old.degenerate);
  EXPECT_EQ(now.rank, old.rank);
  EXPECT_EQ(now.dimension, old.dimension);
  Worst worst;
  const auto scalar = [&](double a, double b, const std::string &name) {
    Eigen::Matrix<double, 1, 1> x, y;
    x << a;
    y << b;
    worst.note(relativeDifference(x, y), name);
  };
  const std::pair<std::string_view, const legacy::Group *> pairs[] = {
      {mslam::kLidarGroup, &old.lidar},
      {mslam::kImuGroup, &old.preintegration},
      {mslam::kImuPriorGroup, &old.prior}};
  for (const auto &[name, group] : pairs) {
    const mslam::ConfidenceGroup *g = now.group(name);
    if (g == nullptr) {
      EXPECT_EQ(group->residuals, 0U) << name;
      continue;
    }
    EXPECT_EQ(g->residuals, group->residuals) << name;
    const std::string n(name);
    scalar(g->chi2, group->chi2, n + " chi2");
    scalar(g->share, group->share, n + " share");
    scalar(g->redundancy, group->redundancy, n + " redundancy");
    scalar(g->consistency, group->consistency, n + " consistency");
  }
  scalar(now.variance_factor, old.variance_factor, "variance factor");
  worst.note(relativeDifference(now.pose_covariance, old.pose_covariance),
             "pose covariance");
  worst.note(relativeDifference(now.sensor_covariance, old.sensor_covariance),
             "sensor covariance");
  if (std::isfinite(old.sigma_translation_max)) {
    scalar(now.sigma_translation_max, old.sigma_translation_max, "sigma t");
  } else {
    EXPECT_TRUE(std::isinf(now.sigma_translation_max));
  }
  if (std::isfinite(old.sigma_rotation_max)) {
    scalar(now.sigma_rotation_max, old.sigma_rotation_max, "sigma r");
  } else {
    EXPECT_TRUE(std::isinf(now.sigma_rotation_max));
  }
  worst.note(relativeDifference(now.translation_information,
                                old.translation_information),
             "translation information");
  worst.note(
      relativeDifference(now.rotation_information, old.rotation_information),
      "rotation information");
  return worst;
}

/// The LiDAR information of @p scan against @p map_cloud at @p pose
/// (sensor-centred, as the registrations compute it), the scan moved there.
mslam::PlaneInformation planeInformation(const mslam::PointCloud &map_cloud,
                                         mslam::PointCloud scan,
                                         const Eigen::Affine3d &pose) {
  mslam::VoxelHashMap map(0.1F, 5);
  mslam::PointCloud moved = map_cloud;
  mslam::transformCloud(pose, moved);
  map.addScan(moved);
  mslam::IcpWorkspace workspace(
      mslam::IcpParameters{3, 3, 0.3F}, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>());
  workspace.begin(map, scan, pose);
  workspace.findPlaneConstraints(map);
  const Eigen::Vector3d sensor = pose.translation();
  return workspace.informationAfter(Eigen::Affine3d::Identity(), sensor);
}

} // namespace

// LiDAR-only: a room, a corridor and a floor (degenerate), near and far from
// the origin.
TEST(ConfidenceGroups, LidarOnlyMatchesTheFixedGroupImplementation) {
  std::mt19937 rng(5);
  mslam::PointCloud noisy = sampleSeparatedRoom(800, 2);
  addNormalNoise(noisy, 0.005, rng);
  const std::tuple<const char *, mslam::PointCloud, mslam::PointCloud>
      scenes[] = {
          {"room", sampleSeparatedRoom(4000, 1), noisy},
          {"corridor", sampleCorridor(3000, 1, 4.0F),
           sampleCorridor(600, 2, 3.0F)},
          {"floor", sampleFloor(3000, 1, 3.0F), sampleFloor(600, 2, 2.0F)}};
  for (const auto &[name, map_cloud, scan] : scenes) {
    for (const Eigen::Affine3d &pose :
         {mslam::toAffine(0.1, -0.2, 0.05, 0.01, -0.02, 0.3),
          mslam::toAffine(200.0, -150.0, 30.0, 0.0, 0.0, 2.1)}) {
      SCOPED_TRACE(name);
      const mslam::PlaneInformation info =
          planeInformation(map_cloud, scan, pose);
      ASSERT_GT(info.count, 100U);
      const auto now = mslam::lidarConfidence(info, pose);
      const auto old = legacy::lidarConfidence(info, pose);
      const Worst worst = compareWithLegacy(now, old);
      // Near the origin to rounding. 250 m out and turned, the corridor's
      // free x is only nearly free (float coordinates), H is close to
      // singular, and the old fixed-size and the new dynamic eigen solvers
      // split it differently: 8e-10 measured.
      EXPECT_LT(worst.value, pose.translation().norm() > 1.0 ? 1e-9 : 1e-12)
          << worst.what;
      std::cout << "lidar-only " << name << " |t| " << pose.translation().norm()
                << ": largest relative difference " << worst.value << " ("
                << worst.what << ")\n";
    }
  }
}

// The IMU path: the LiDAR group and the factor's two groups, the factor in the
// left increment (centred by confidence()), at the origin and 200 m away.
TEST(ConfidenceGroups, ImuPathMatchesTheFixedGroupImplementation) {
  mslam::ImuPreintegrator preintegrator{mslam::ImuNoiseParams{}};
  for (int i = 0; i < 10; ++i) {
    preintegrator.integrate(Eigen::Vector3d(0.01, -0.02, 0.03),
                            Eigen::Vector3d(0.2, -0.1, 9.81), 0.005);
  }
  const Factor factor(preintegrator, 0.003);
  std::mt19937 rng(9);
  mslam::PointCloud noisy = sampleSeparatedRoom(800, 2);
  addNormalNoise(noisy, 0.005, rng);
  const std::array<Eigen::Vector3d, 2> offsets{
      Eigen::Vector3d::Zero(), Eigen::Vector3d(200.0, -150.0, 30.0)};
  for (const Eigen::Vector3d &offset : offsets) {
    Eigen::Affine3d pose_i = mslam::toAffine(0.1, 0.2, 0.0, 0.01, 0.0, 0.4);
    Eigen::Affine3d pose_j = mslam::toAffine(0.11, 0.21, 0.0, 0.012, 0.0, 0.41);
    pose_i.translation() += offset;
    pose_j.translation() += offset;
    Eigen::Matrix<double, Factor::kInputDim, 1> input;
    mslam::poseToStorage(pose_i, input.data());
    input.tail<9>() << 0.2, 0.1, 0.0, 1e-4, 0.0, 0.0, 0.0, 0.01, 0.0;
    Eigen::Matrix<double, Factor::kAmbientDim, 1> x;
    mslam::poseToStorage(pose_j, x.data());
    x.segment<9>(12) << 0.21, 0.1, 0.0, 1e-4, 0.0, 0.0, 0.0, 0.01, 0.0;
    x.segment<9>(21) = input.tail<9>();
    const mslam::ImuFactorLinearization imu =
        mslam::linearizeImuFactor(factor, x.data(), input.data());
    // A room (strong LiDAR) and a floor (weak, so the IMU carries a part).
    for (const auto &[name, map_cloud, scan] :
         {std::tuple{"room", sampleSeparatedRoom(4000, 1), noisy},
          std::tuple{"floor", sampleFloor(3000, 1, 3.0F),
                     sampleFloor(600, 2, 2.0F)}}) {
      SCOPED_TRACE(name);
      const mslam::PlaneInformation info =
          planeInformation(map_cloud, scan, pose_j);
      const auto now = mslam::imuConfidence(info, imu, pose_j);
      const auto old = legacy::imuConfidence(info, imu, pose_j);
      const Worst worst = compareWithLegacy(now, old);
      // Near the origin to rounding; 200 m out the centring is done on the
      // information (B^T H B) instead of the jacobian, which cancels terms of
      // the lever arm's size: 4e-11 measured.
      EXPECT_LT(worst.value, offset.norm() > 0.0 ? 1e-9 : 1e-12) << worst.what;
      std::cout << "imu " << name << " |t| " << pose_j.translation().norm()
                << ": largest relative difference " << worst.value << " ("
                << worst.what << ")\n";
      // The pose shares sum to 6, all shares to 24.
      double pose_shares = 0.0;
      double shares = 0.0;
      for (const auto &g : now.groups) {
        pose_shares += g.pose_share;
        shares += g.share;
      }
      EXPECT_NEAR(pose_shares, 6.0, 1e-8);
      EXPECT_NEAR(shares, 24.0, 1e-8);
      // The LiDAR constrains only the pose: its pose share is its share.
      EXPECT_NEAR(now.lidar().pose_share, now.lidar().share, 1e-9);
    }
  }
}

// A new sensor as one more group: a relative-pose measurement of the sensor's
// x only (one residual, sigma 2 cm), given in the left increment as a model's
// jacobian would be, in the corridor where the LiDAR alone leaves x free.
TEST(ConfidenceGroups, AnExtraPoseOnlyGroupFillsTheCorridorsFreeDirection) {
  constexpr double kSigma = 0.02;
  // The sensor 50 m from the origin (the scene moved with it), so the
  // group's left-increment columns carry a lever arm that confidence() must
  // centre away.
  const Eigen::Affine3d pose = mslam::toAffine(50.0, -20.0, 3.0, 0.0, 0.0, 0.0);
  const mslam::PlaneInformation lidar = planeInformation(
      sampleCorridor(3000, 1, 4.0F), sampleCorridor(600, 2, 3.0F), pose);

  // Sensor-centred row [e_x / sigma, 0]; in the left increment d = A^-1 d_c
  // the row is J_c A with A = [[I, -[t]x], [0, I]].
  Eigen::Matrix<double, 1, 6> centred_row = Eigen::Matrix<double, 1, 6>::Zero();
  centred_row(0) = 1.0 / kSigma;
  Matrix6d A = Matrix6d::Identity();
  A.topRightCorner<3, 3>() = -skew(pose.translation());
  const Eigen::Matrix<double, 1, 6> row = centred_row * A;
  Eigen::VectorXd r(1);
  r << 0.5; // half a sigma off
  const mslam::GroupInformation wheel =
      mslam::fromResiduals("wheel_odometry", r, row);

  const std::array<mslam::GroupInformation, 1> lidar_only{
      mslam::lidarGroup(lidar)};
  const auto before = mslam::confidence(lidar_only, pose);
  ASSERT_TRUE(before.valid);
  EXPECT_TRUE(before.degenerate);
  EXPECT_EQ(before.rank, 5);
  EXPECT_TRUE(std::isinf(before.sigma_translation_max));

  const std::array<mslam::GroupInformation, 2> groups{mslam::lidarGroup(lidar),
                                                      wheel};
  const auto c = mslam::confidence(groups, pose);
  ASSERT_TRUE(c.valid);
  EXPECT_FALSE(c.degenerate);
  EXPECT_EQ(c.rank, 6);
  EXPECT_EQ(c.dimension, 6);
  const mslam::ConfidenceGroup *extra = c.group("wheel_odometry");
  ASSERT_NE(extra, nullptr);
  EXPECT_NEAR(extra->pose_share, 1.0, 1e-9);
  EXPECT_NEAR(extra->share, extra->pose_share, 1e-12);
  EXPECT_NEAR(c.lidar().pose_share, 5.0, 1e-9);
  EXPECT_NEAR(extra->pose_share + c.lidar().pose_share, 6.0, 1e-9);
  // No redundancy in one residual that determines one dimension.
  EXPECT_NEAR(extra->redundancy, 0.0, 1e-9);
  // Its own information: 1 / sigma^2 along the sensor's x, nothing else.
  EXPECT_NEAR(extra->translation_information(2), 1.0 / (kSigma * kSigma), 1e-6);
  EXPECT_NEAR(extra->translation_information(1), 0.0, 1e-6);
  EXPECT_NEAR(extra->translation_information(0), 0.0, 1e-6);
  EXPECT_NEAR(extra->translation_directions(0, 2), 1.0, 1e-9);
  EXPECT_LT(extra->rotation_information.maxCoeff(), 1e-6);
  // The x sigma is now finite: about sigma (the LiDAR adds nothing there).
  EXPECT_TRUE(std::isfinite(c.sigma_translation_max));
  // The LiDAR localizability is the LiDAR's alone, per point, unchanged.
  EXPECT_TRUE(c.translation_information == before.translation_information);
}

TEST(ConfidenceGroups, FromResidualsIsTheInformationForm) {
  std::mt19937 rng(3);
  std::normal_distribution<double> gauss;
  Eigen::VectorXd r(5);
  Eigen::MatrixXd J(5, 24);
  for (int i = 0; i < 5; ++i) {
    r(i) = gauss(rng);
    for (int j = 0; j < 24; ++j) {
      J(i, j) = gauss(rng);
    }
  }
  const mslam::GroupInformation g = mslam::fromResiduals("x", r, J);
  EXPECT_EQ(g.name, "x");
  EXPECT_EQ(g.residuals, 5U);
  EXPECT_EQ(g.frame, mslam::GroupFrame::LeftIncrement);
  EXPECT_LT(relativeError(g.information, J.transpose() * J), 1e-15);
  EXPECT_NEAR(g.chi2, r.squaredNorm(), 1e-15);
  EXPECT_THROW(mslam::fromResiduals("y", r, J.topRows(4)),
               std::invalid_argument);

  // The IMU groups are the factor's rows split 15 / 9.
  mslam::ImuFactorLinearization imu;
  imu.jacobian = Eigen::Matrix<double, 24, 24>::Random();
  imu.residual = Eigen::Matrix<double, 24, 1>::Random();
  const auto [preintegration, prior] = mslam::imuGroups(imu);
  EXPECT_EQ(preintegration.name, "imu");
  EXPECT_EQ(prior.name, "imu_prior");
  EXPECT_EQ(preintegration.residuals, 15U);
  EXPECT_EQ(prior.residuals, 9U);
  EXPECT_LT(relativeError(preintegration.information + prior.information,
                          imu.jacobian.transpose() * imu.jacobian),
            1e-14);
}

TEST(ConfidenceGroups, GroupsOfAnotherSizeAreRefused) {
  mslam::GroupInformation a{"a", Eigen::MatrixXd::Identity(24, 24), 1.0, 30};
  mslam::GroupInformation b{"b", Eigen::MatrixXd::Identity(15, 15), 1.0, 30};
  mslam::GroupInformation pose_only{"c", Eigen::MatrixXd::Identity(6, 6), 1.0,
                                    30};
  mslam::GroupInformation not_square{"d", Eigen::MatrixXd::Identity(6, 5), 1.0,
                                     30};
  EXPECT_THROW(mslam::confidence(std::array{a, b}, Eigen::Affine3d::Identity()),
               std::invalid_argument);
  EXPECT_THROW(
      mslam::confidence(std::array{not_square}, Eigen::Affine3d::Identity()),
      std::invalid_argument);
  // A pose-only group is embedded.
  const auto c =
      mslam::confidence(std::array{a, pose_only}, Eigen::Affine3d::Identity());
  EXPECT_EQ(c.dimension, 24);
  EXPECT_TRUE(c.valid);
  EXPECT_NEAR(c.group("c")->share, c.group("c")->pose_share, 1e-12);
}

// Slam::lastConfidence() on its three paths.
TEST(SlamConfidence, IsFilledOnEveryPath) {
  constexpr double kGravity = 9.80665;
  struct Path {
    const char *name;
    bool with_imu;
    mslam::ImuFusion fusion;
    int dimension;
  };
  for (const Path &path :
       {Path{"lidar_only", false, mslam::ImuFusion::PreintegrationFactor, 6},
        Path{"preintegration", true, mslam::ImuFusion::PreintegrationFactor,
             24},
        Path{"dead_reckoning", true, mslam::ImuFusion::DeadReckoning, 6}}) {
    SCOPED_TRACE(path.name);
    auto map = std::make_shared<mslam::VoxelHashMap>(0.1F, 5);
    map->addScan(sampleSeparatedRoom(4000, 1));
    mslam::SlamConfiguration config;
    config.with_imu = path.with_imu;
    config.parameters.imu_fusion = path.fusion;
    config.parameters.max_correspondence_distance = 0.3F;
    mslam::Slam slam(silentLogger(), config, map);
    EXPECT_FALSE(slam.lastConfidence().valid);

    msensor::IMUData imu{};
    imu.az = static_cast<float>(kGravity);
    for (int i = 0; i < 10; ++i) {
      imu.header.timestamp = 1'000'000'000ULL + 5'000'000ULL * i;
      slam.Predict(imu);
    }
    msensor::Scan3DI scan;
    scan.points = sampleSeparatedRoom(800, 2);
    slam.Update(scan);
    const auto &c = slam.lastConfidence();
    ASSERT_TRUE(c.valid);
    EXPECT_EQ(c.dimension, path.dimension);
    EXPECT_EQ(c.lidar().residuals, slam.lastFit().matched);
  }
}

// The monitor: one sample per scan, the run summary over the valid ones, the
// window line every kWindowScans scans and the edge-triggered warning.
TEST(ConfidenceMonitor, LogsWindowsAndTheLowLidarShareEdges) {
  std::ostringstream stream;
  auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(stream);
  auto logger = std::make_shared<spdlog::logger>("confidence", sink);
  logger->set_level(spdlog::level::info);
  logger->set_pattern("%l %v");
  mslam::ConfidenceMonitor monitor(logger);

  mslam::RegistrationConfidence good;
  good.valid = true;
  const auto group = [](std::string name, std::size_t residuals, double share,
                        double pose_share) {
    mslam::ConfidenceGroup g;
    g.name = std::move(name);
    g.residuals = residuals;
    g.share = share;
    g.pose_share = pose_share;
    g.redundancy = static_cast<double>(residuals) - share;
    g.consistency = 1.0;
    return g;
  };
  good.groups = {group("lidar", 1000, 5.9, 5.9), group("imu", 15, 15.0, 0.08),
                 group("imu_prior", 9, 3.1, 0.02)};
  good.variance_factor = 1e-4;
  good.sigma_translation_max = 0.002;
  good.sigma_rotation_max = 0.0005;
  good.translation_information = Eigen::Vector3d(0.1, 0.2, 0.3);
  good.rotation_information = Eigen::Vector3d(0.5, 1.0, 2.0);
  mslam::RegistrationConfidence weak = good;
  weak.groups[0].share = 4.0;
  weak.groups[0].pose_share = 4.0;
  weak.groups[1].pose_share = 2.0;
  weak.translation_information(0) = 0.001;

  for (std::size_t scan = 1; scan <= 40; ++scan) {
    const bool is_weak = scan >= 5 && scan <= 8;
    monitor.add(scan, static_cast<std::int64_t>(scan) * 1000,
                is_weak ? weak : good);
  }
  monitor.add(41, 41000, mslam::RegistrationConfidence{}); // invalid

  const std::string log = stream.str();
  // One warning for the four weak scans, one recovery.
  std::size_t warnings = 0;
  for (std::size_t at = log.find("warning"); at != std::string::npos;
       at = log.find("warning", at + 1)) {
    ++warnings;
  }
  EXPECT_EQ(warnings, 1U) << log;
  EXPECT_NE(log.find("LiDAR share 4.00 < 5 at scan 5"), std::string::npos)
      << log;
  EXPECT_NE(log.find("back at 5.90 at scan 9"), std::string::npos) << log;
  EXPECT_NE(log.find("Confidence scans 1-20: n=20"), std::string::npos) << log;
  EXPECT_NE(log.find("Confidence scans 21-40: n=20"), std::string::npos) << log;
  EXPECT_EQ(log.find("debug"), std::string::npos);

  const auto summary = monitor.summary();
  EXPECT_EQ(summary.scans, 41U);
  EXPECT_EQ(summary.valid, 40U);
  EXPECT_EQ(summary.low_lidar_share, 4U);
  EXPECT_DOUBLE_EQ(summary.lidar_share_min, 4.0);
  EXPECT_NEAR(summary.sigma_t_median_mm, 2.0, 1e-12);
  EXPECT_DOUBLE_EQ(summary.loc_t_min, 0.001);
  EXPECT_EQ(summary.loc_t_min_scan, 5U);
  EXPECT_NE(mslam::formatConfidenceSummary(summary).find("n=41 valid=40"),
            std::string::npos);
  // The groups' pose-share medians, in order of appearance, appended.
  ASSERT_EQ(summary.pose_share_median.size(), 3U);
  EXPECT_EQ(summary.pose_share_median[0].name, "lidar");
  EXPECT_NEAR(summary.pose_share_median[0].pose_share, 5.9, 1e-6);
  EXPECT_NEAR(summary.pose_share_median[1].pose_share, 0.08, 1e-6);
  const std::string line = mslam::formatConfidenceSummary(summary);
  EXPECT_NE(line.find("| pose share median: lidar 5.900 imu 0.080 imu_prior "
                      "0.020"),
            std::string::npos)
      << line;
}
