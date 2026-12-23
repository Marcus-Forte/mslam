// ScanTrust: the information it is computed from against central differences,
// the sigmas against an independent computation and a Monte Carlo check,
// degenerate and tiny scenes, independence of the origin, and the trust the
// registrations and Slam report.

#include "SyntheticScene.hh"

#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/CorrespondenceFinder.hh"
#include "mslam/slam/ImuPreintegration.hh"
#include "mslam/slam/SE3.hh"
#include "mslam/slam/SE3Manifold.hh"
#include "mslam/slam/Slam.hh"
#include "mslam/slam/Transform.hh"
#include "mslam/slam/registration/IcpWorkspace.hh"
#include "mslam/slam/registration/ImuRegistration.hh"
#include "mslam/slam/registration/PointDistance.hh"
#include "mslam/slam/registration/PointToPlaneRegistration.hh"
#include "mslam/slam/registration/ScanTrust.hh"
#include "mslam/utils/Parallel.hh"

#include "moptim/NumericalCostCentral.hh"

#include <cmath>
#include <gtest/gtest.h>
#include <random>
#include <spdlog/spdlog.h>

namespace {

using mslam::Matrix6d;

std::shared_ptr<spdlog::logger> silentLogger() {
  auto logger = spdlog::default_logger();
  logger->set_level(spdlog::level::off);
  return logger;
}

double relativeError(const Eigen::MatrixXd &a, const Eigen::MatrixXd &b) {
  return (a - b).norm() / std::max(b.norm(), 1e-300);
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

mslam::ScanTrust alignedTrust(const mslam::PointCloud &map_cloud,
                              const mslam::PointCloud &scan) {
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(map_cloud);
  auto registration = makeRegistration();
  registration.Align(mslam::SlamState{}, map, scan);
  return registration.lastTrust();
}

/// The largest sigma of a 3x3 covariance block, by the plain definition.
double sigmaOf(const Eigen::Matrix3d &covariance) {
  return std::sqrt(Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(covariance)
                       .eigenvalues()
                       .maxCoeff());
}

double smallestEigenvalue(const Eigen::Matrix3d &block) {
  return Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(block)
      .eigenvalues()
      .minCoeff();
}

void expectSameTrust(const mslam::ScanTrust &a, const mslam::ScanTrust &b) {
  EXPECT_EQ(a.position_sigma_m, b.position_sigma_m);
  EXPECT_EQ(a.rotation_sigma_rad, b.rotation_sigma_rad);
  EXPECT_EQ(a.translation_information, b.translation_information);
  EXPECT_EQ(a.rotation_information, b.rotation_information);
  EXPECT_EQ(a.noise_estimated, b.noise_estimated);
}

/// Sensor-centred constraints at @p pose built from exact rows (doubles): the
/// same sensor-frame points, normals and residuals wherever the sensor is.
mslam::PlaneInformation exactInformation(const Eigen::Affine3d &pose,
                                         int count) {
  std::mt19937 rng(7);
  std::normal_distribution<double> gauss(0.0, 1.0);
  const Eigen::Matrix3d R = pose.linear();
  const Eigen::Vector3d t = pose.translation();
  mslam::PlaneInformation info;
  for (int i = 0; i < count; ++i) {
    const Eigen::Vector3d p(3.0 * gauss(rng), 3.0 * gauss(rng), gauss(rng));
    const Eigen::Vector3d normal(gauss(rng), gauss(rng), gauss(rng));
    const double residual = 0.01 * gauss(rng);
    const Eigen::Vector3d q = R * p + t;
    const Eigen::Vector3d n = R * normal.normalized();
    Eigen::Matrix<double, 6, 1> row;
    row << n, (q - t).cross(n);
    info.information += row * row.transpose();
    info.chi2 += residual * residual;
  }
  info.count = static_cast<std::size_t>(count);
  return info;
}

} // namespace

// H of informationAfter() with centre 0 is J^T J of the point-to-plane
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
  A_inverse.topRightCorner<3, 3>() = mslam::hat(centre);
  const Matrix6d expected =
      A_inverse.transpose() * info.information * A_inverse;
  EXPECT_LT(relativeError(workspace.informationAfter(delta, centre).information,
                          expected),
            1e-12);
}

// What the localization start takes from a workspace whose constraints were
// built at the pose: H = sum [n; r x n][n; r x n]^T with r = q - t.
TEST(IcpWorkspaceInformation, AtTheIdentityIsTheSumOverTheConstraints) {
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(test::sampleRoom(400.0F, 1));
  const mslam::PointCloud scan = test::sampleRoom(100.0F, 2, 2.5F);
  mslam::IcpWorkspace workspace(
      mslam::IcpParameters{3, 3, 0.3F}, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>());
  workspace.begin(map, scan, Eigen::Affine3d::Identity());
  ASSERT_GT(workspace.findPlaneConstraints(map), 500U);

  const Eigen::Vector3d centre(0.7, -0.3, 0.25);
  Matrix6d expected = Matrix6d::Zero();
  for (const auto &constraint : workspace.planeInputs()) {
    const Eigen::Vector3d r = constraint.head<3>() - centre;
    const Eigen::Vector3d n = constraint.tail<3>();
    Eigen::Matrix<double, 6, 1> row;
    row.head<3>() = n;
    row.tail<3>() = r.cross(n);
    expected += row * row.transpose();
  }
  const mslam::PlaneInformation info =
      workspace.informationAfter(Eigen::Affine3d::Identity(), centre);
  EXPECT_EQ(info.count, workspace.planeInputs().size());
  EXPECT_LT(relativeError(info.information, expected), 1e-12);
}

TEST(InformationPerConstraint, SmallestEigenvalueOfEachBlockOverTheCount) {
  Matrix6d information = Matrix6d::Zero();
  information.diagonal() << 50.0, 20.0, 30.0, 400.0, 100.0, 200.0;
  // The blocks alone count: the coupling does not enter.
  information(0, 3) = information(3, 0) = 7.0;
  const mslam::InformationPerConstraint structure =
      mslam::informationPerConstraint(information, 100);
  EXPECT_DOUBLE_EQ(structure.translation, 0.2);
  EXPECT_DOUBLE_EQ(structure.rotation, 1.0);
}

// The sigmas against their definition computed another way: H from the central
// differences of Point3PlaneDistance, moved to the sensor-centred step, and
// sigma0^2 H^-1 by Cholesky, far enough from the origin for the centring to
// matter.
TEST(ScanTrust, MatchesAnIndependentComputation) {
  const Eigen::Affine3d pose =
      mslam::toAffine(6.0, -4.0, 2.0, 0.02, -0.01, 0.3);
  mslam::PointCloud map_cloud = sampleSeparatedRoom(4000, 1);
  mslam::transformCloud(pose, map_cloud);
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(map_cloud);
  mslam::PointCloud scan = sampleSeparatedRoom(800, 2);
  std::mt19937 rng(3);
  addNormalNoise(scan, 0.005, rng);

  mslam::IcpWorkspace workspace(
      mslam::IcpParameters{3, 3, 0.3F}, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>());
  workspace.begin(map, scan, pose);
  const std::size_t count = workspace.findPlaneConstraints(map);
  ASSERT_GT(count, 1000U);
  const Eigen::Vector3d sensor = pose.translation();
  const mslam::ScanTrust trust = mslam::scanTrust(
      workspace.informationAfter(Eigen::Affine3d::Identity(), sensor));

  const auto manifold = std::make_shared<mslam::SE3Manifold>();
  moptim::NumericalCostCentral<mslam::Point3PlaneDistance, double> numerical(
      workspace.planeInputs().front().data(), workspace.planeOffsets().data(),
      count, 6, 1, manifold, mslam::Point3PlaneDistance(pose), 6);
  Eigen::Matrix<double, 12, 1> x;
  mslam::poseToStorage(pose, x.data());
  Matrix6d JTJ;
  Eigen::Matrix<double, 6, 1> JTb;
  double cost = 0.0;
  numerical.computeLinearSystem(x.data(), JTJ.data(), JTb.data(), cost);
  // rho = u + [t]x omega.
  Matrix6d to_left = Matrix6d::Identity();
  to_left.topRightCorner<3, 3>() = mslam::hat(sensor);
  const Matrix6d H = to_left.transpose() * JTJ * to_left;
  double chi2 = 0.0;
  for (std::size_t i = 0; i < count; ++i) {
    const auto &input = workspace.planeInputs()[i];
    const double residual =
        workspace.planeOffsets()[i] - input.tail<3>().dot(input.head<3>());
    chi2 += residual * residual;
  }
  const Matrix6d P = chi2 / static_cast<double>(count - 6) *
                     H.llt().solve(Matrix6d::Identity());
  const double position = sigmaOf(P.topLeftCorner<3, 3>());
  const double rotation = sigmaOf(P.bottomRightCorner<3, 3>());

  EXPECT_TRUE(trust.noise_estimated);
  EXPECT_NEAR(trust.position_sigma_m, position, 1e-6 * position);
  EXPECT_NEAR(trust.rotation_sigma_rad, rotation, 1e-6 * rotation);
  const double m = static_cast<double>(count);
  EXPECT_NEAR(trust.translation_information,
              smallestEigenvalue(H.topLeftCorner<3, 3>()) / m, 1e-6);
  EXPECT_NEAR(trust.rotation_information,
              smallestEigenvalue(H.bottomRightCorner<3, 3>()) / m, 1e-5);
}

// Independent Gaussian noise along the surface normal on a scene of three
// separate planes: the sample covariance of the registered position over many
// noisy scans has about the largest sigma the scans report. (Range noise, along
// the ray, has a variance which differs from point to point; sigma0^2 H^-1
// assumes one variance and over-reports then.)
TEST(ScanTrust, MonteCarloSigmaMatchesTheSampleSpread) {
  constexpr int kTrials = 150;
  constexpr double kSigma = 0.01; // m
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(sampleSeparatedRoom(12000, 1));
  const mslam::PointCloud clean = sampleSeparatedRoom(500, 2);
  auto registration = makeRegistration();
  std::mt19937 rng(11);

  std::vector<Eigen::Matrix<double, 6, 1>> errors;
  double position_variance = 0.0;
  double rotation_variance = 0.0;
  for (int trial = 0; trial < kTrials; ++trial) {
    mslam::PointCloud scan = clean;
    addNormalNoise(scan, kSigma, rng);
    const auto state = registration.Align(mslam::SlamState{}, map, scan);
    const mslam::ScanTrust &trust = registration.lastTrust();
    // The pose stays at the origin, so rho is the sensor's position error.
    errors.push_back(mslam::se3Log(mslam::toAffine(state)));
    position_variance += std::pow(trust.position_sigma_m, 2) / kTrials;
    rotation_variance += std::pow(trust.rotation_sigma_rad, 2) / kTrials;
  }

  Eigen::Matrix<double, 6, 1> mean = Eigen::Matrix<double, 6, 1>::Zero();
  for (const auto &e : errors) {
    mean += e / kTrials;
  }
  Matrix6d sample = Matrix6d::Zero();
  for (const auto &e : errors) {
    sample += (e - mean) * (e - mean).transpose() / (kTrials - 1);
  }
  // A variance estimated from 150 samples has a relative standard error of
  // about 0.12.
  const double position_ratio =
      std::pow(sigmaOf(sample.topLeftCorner<3, 3>()), 2) / position_variance;
  const double rotation_ratio =
      std::pow(sigmaOf(sample.bottomRightCorner<3, 3>()), 2) /
      rotation_variance;
  EXPECT_GT(position_ratio, 0.6);
  EXPECT_LT(position_ratio, 1.5);
  EXPECT_GT(rotation_ratio, 0.6);
  EXPECT_LT(rotation_ratio, 1.5);
}

// A room fixes every direction; a corridor along x leaves x free; a floor
// leaves x, y and the yaw free.
TEST(ScanTrust, IsInfiniteOnlyWhereADirectionIsFree) {
  const auto room =
      alignedTrust(sampleSeparatedRoom(4000, 1), sampleSeparatedRoom(800, 2));
  EXPECT_TRUE(std::isfinite(room.position_sigma_m));
  EXPECT_TRUE(std::isfinite(room.rotation_sigma_rad));
  EXPECT_GT(room.translation_information, 0.2);
  EXPECT_GT(room.rotation_information, 0.1);

  const auto corridor =
      alignedTrust(sampleCorridor(3000, 1, 4.0F), sampleCorridor(600, 2, 3.0F));
  EXPECT_TRUE(corridor.noise_estimated);
  EXPECT_TRUE(std::isinf(corridor.position_sigma_m));
  EXPECT_TRUE(std::isfinite(corridor.rotation_sigma_rad));
  EXPECT_LT(corridor.translation_information, 1e-9);
  EXPECT_GT(corridor.rotation_information, 0.1);

  const auto floor =
      alignedTrust(sampleFloor(3000, 1, 3.0F), sampleFloor(600, 2, 2.0F));
  EXPECT_TRUE(floor.noise_estimated);
  EXPECT_TRUE(std::isinf(floor.position_sigma_m));
  EXPECT_TRUE(std::isinf(floor.rotation_sigma_rad));
  EXPECT_LT(floor.translation_information, 1e-9);
  EXPECT_LT(floor.rotation_information, 1e-9);
}

// The same constraints seen 200 m away (and turned) give the same numbers.
TEST(ScanTrust, DoesNotDependOnTheOrigin) {
  const auto near = mslam::scanTrust(
      exactInformation(mslam::toAffine(0.5, -0.2, 0.1, 0.01, 0.02, 0.3), 300));
  const auto far = mslam::scanTrust(exactInformation(
      mslam::toAffine(200.0, -150.0, 30.0, -0.02, 0.01, 2.1), 300));
  EXPECT_NEAR(far.position_sigma_m, near.position_sigma_m,
              1e-9 * near.position_sigma_m);
  EXPECT_NEAR(far.rotation_sigma_rad, near.rotation_sigma_rad,
              1e-9 * near.rotation_sigma_rad);
  EXPECT_NEAR(far.translation_information, near.translation_information, 1e-9);
  EXPECT_NEAR(far.rotation_information, near.rotation_information, 1e-9);
}

TEST(ScanTrust, NeedsMoreConstraintsThanUnknowns) {
  const mslam::ScanTrust none = mslam::scanTrust({});
  EXPECT_FALSE(none.noise_estimated);
  EXPECT_TRUE(std::isinf(none.position_sigma_m));
  EXPECT_TRUE(std::isinf(none.rotation_sigma_rad));
  EXPECT_EQ(none.translation_information, 0.0);
  EXPECT_EQ(none.rotation_information, 0.0);

  // Six constraints on six directions: the structure is there, no residual is
  // left over.
  const Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  const auto six = mslam::scanTrust(exactInformation(pose, 6));
  EXPECT_FALSE(six.noise_estimated);
  EXPECT_TRUE(std::isinf(six.position_sigma_m));
  EXPECT_TRUE(std::isinf(six.rotation_sigma_rad));
  EXPECT_GT(six.translation_information, 0.0);

  const auto seven = mslam::scanTrust(exactInformation(pose, 7));
  EXPECT_TRUE(seven.noise_estimated);
  EXPECT_TRUE(std::isfinite(seven.position_sigma_m));
  EXPECT_TRUE(std::isfinite(seven.rotation_sigma_rad));
}

// The registrations report the default when the last round found nothing.
TEST(ScanTrust, ARegistrationWithoutConstraintsReportsNone) {
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(test::sampleRoom(400.0F, 1));
  mslam::PointCloud far_scan;
  far_scan.emplace_back(100.0F, 100.0F, 100.0F, 1.0F);
  auto registration = makeRegistration();
  registration.Align(mslam::SlamState{}, map,
                     test::sampleRoom(100.0F, 2, 2.5F));
  EXPECT_TRUE(registration.lastTrust().noise_estimated);
  registration.Align(mslam::SlamState{}, map, far_scan);
  EXPECT_FALSE(registration.lastFit().valid);
  expectSameTrust(registration.lastTrust(), mslam::ScanTrust{});
}

// The trust is the scan's alone: in a corridor the IMU factor holds the pose,
// and the position along it is still reported as free.
TEST(ScanTrust, DoesNotCountTheImu) {
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(sampleCorridor(3000, 1, 4.0F));
  mslam::ImuPreintegrator preintegrator{mslam::ImuNoiseParams{}};
  for (int i = 0; i < 10; ++i) {
    preintegrator.integrate(Eigen::Vector3d::Zero(),
                            Eigen::Vector3d(0.0, 0.0, 9.80665), 0.005);
  }
  mslam::ImuRegistration registration(
      5, 5, 0.3F, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>());
  registration.Align(mslam::SlamState{}, map, sampleCorridor(600, 2, 3.0F),
                     mslam::SlamState{}, preintegrator);
  EXPECT_TRUE(std::isinf(registration.lastTrust().position_sigma_m));
  EXPECT_TRUE(std::isfinite(registration.lastTrust().rotation_sigma_rad));
}

// The scan samples the map's surfaces at other places, so the 3D distance to
// the nearest map point (point-to-point) is several times the distance to its
// plane: the fit's RMS shows which metric the registration ran with.
TEST(RegistrationMetric, TheConfigReachesBothSlamRegistrations) {
  constexpr double kGravity = 9.80665;
  for (const bool with_imu : {false, true}) {
    SCOPED_TRACE(with_imu);
    const auto rmsWith = [&](mslam::RegistrationMetric metric) {
      auto map = std::make_shared<mslam::VoxelHashMap>(0.1F, 5);
      map->addScan(sampleSeparatedRoom(4000, 1));
      mslam::SlamConfiguration config;
      config.with_imu = with_imu;
      config.parameters.max_correspondence_distance = 0.3F;
      config.parameters.registration_metric = metric;
      mslam::Slam slam(silentLogger(), config, map);
      msensor::IMUData imu{};
      imu.az = static_cast<float>(kGravity);
      for (int i = 0; i < 10; ++i) {
        imu.header.timestamp = 1'000'000'000ULL + 5'000'000ULL * i;
        slam.Predict(imu);
      }
      msensor::Scan3DI scan;
      scan.points = sampleSeparatedRoom(800, 2);
      slam.Update(scan);
      EXPECT_TRUE(slam.lastFit().valid);
      EXPECT_LE(slam.lastFit().matched, slam.lastFit().points);
      return slam.lastFit().rms_m;
    };
    EXPECT_GT(rmsWith(mslam::RegistrationMetric::PointToPoint),
              3.0 * rmsWith(mslam::RegistrationMetric::PointToPlane));
  }
}

TEST(ScanTrust, IsBitIdenticalWithFourThreads) {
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
  ASSERT_TRUE(sequential.lastTrust().noise_estimated);
  expectSameTrust(parallel.lastTrust(), sequential.lastTrust());
}

// Slam::lastTrust() on its three paths.
TEST(ScanTrust, IsFilledOnEverySlamPath) {
  constexpr double kGravity = 9.80665;
  struct Path {
    const char *name;
    bool with_imu;
    mslam::ImuFusion fusion;
  };
  for (const Path &path :
       {Path{"lidar_only", false, mslam::ImuFusion::PreintegrationFactor},
        Path{"preintegration", true, mslam::ImuFusion::PreintegrationFactor},
        Path{"dead_reckoning", true, mslam::ImuFusion::DeadReckoning}}) {
    SCOPED_TRACE(path.name);
    auto map = std::make_shared<mslam::VoxelHashMap>(0.1F, 5);
    map->addScan(sampleSeparatedRoom(4000, 1));
    mslam::SlamConfiguration config;
    config.with_imu = path.with_imu;
    config.parameters.imu_fusion = path.fusion;
    config.parameters.max_correspondence_distance = 0.3F;
    mslam::Slam slam(silentLogger(), config, map);
    EXPECT_FALSE(slam.lastTrust().noise_estimated);

    msensor::IMUData imu{};
    imu.az = static_cast<float>(kGravity);
    for (int i = 0; i < 10; ++i) {
      imu.header.timestamp = 1'000'000'000ULL + 5'000'000ULL * i;
      slam.Predict(imu);
    }
    msensor::Scan3DI scan;
    scan.points = sampleSeparatedRoom(800, 2);
    slam.Update(scan);
    const mslam::ScanTrust &trust = slam.lastTrust();
    EXPECT_TRUE(trust.noise_estimated);
    EXPECT_TRUE(std::isfinite(trust.position_sigma_m));
    EXPECT_TRUE(std::isfinite(trust.rotation_sigma_rad));
  }
}
