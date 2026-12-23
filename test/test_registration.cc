#include "SyntheticScene.hh"

#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/CorrespondenceFinder.hh"
#include "mslam/slam/Transform.hh"
#include "mslam/slam/registration/IcpWorkspace.hh"
#include "mslam/slam/registration/PointToPlaneRegistration.hh"

#include "mslam/utils/Parallel.hh"

#include <bit>
#include <cstdint>
#include <gtest/gtest.h>
#include <limits>
#include <random>
#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>
#include <vector>

#include <sstream>

namespace {

std::shared_ptr<spdlog::logger> silentLogger() {
  auto logger = spdlog::default_logger();
  logger->set_level(spdlog::level::off);
  return logger;
}

// The scan is the room seen from a pose displaced by `truth`: registering it
// against the room map must recover that pose. The motions are small because
// the map only looks one voxel (0.1 m) around each point for a correspondence.
class PointToPlaneRecovery
    : public ::testing::TestWithParam<
          std::tuple<double, double, double, double, double, double>> {};

TEST_P(PointToPlaneRecovery, RecoversKnownPose) {
  const auto [x, y, z, roll, pitch, yaw] = GetParam();
  const Eigen::Affine3d truth = mslam::toAffine(x, y, z, roll, pitch, yaw);

  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(test::sampleRoom(400.0F, 1));

  // scan = truth^-1 * (room sampled at another phase): truth * scan lies on
  // the map surfaces.
  mslam::PointCloud scan = test::sampleRoom(150.0F, 2, 2.5F);
  mslam::transformCloud(truth.inverse(), scan);

  mslam::PointToPlaneRegistration registration(
      10, 5, 0.5F, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>());
  const auto state = registration.Align(mslam::SlamState{}, map, scan);

  EXPECT_NEAR(state.position.x(), x, 5e-3);
  EXPECT_NEAR(state.position.y(), y, 5e-3);
  EXPECT_NEAR(state.position.z(), z, 5e-3);
  EXPECT_NEAR(state.rotation.x(), roll, 2e-3);
  EXPECT_NEAR(state.rotation.y(), pitch, 2e-3);
  EXPECT_NEAR(state.rotation.z(), yaw, 2e-3);
}

INSTANTIATE_TEST_SUITE_P(
    SmallMotions, PointToPlaneRecovery,
    ::testing::Values(std::make_tuple(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                      std::make_tuple(0.05, -0.03, 0.02, 0.0, 0.0, 0.0),
                      std::make_tuple(0.0, 0.0, 0.0, 0.01, -0.02, 0.03),
                      std::make_tuple(0.04, 0.03, -0.02, 0.01, 0.008, -0.02)));

TEST(PointToPlaneRegistration, WithoutOverlapReturnsThePriorPose) {
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(test::sampleRoom(400.0F, 1));

  mslam::PointCloud far_scan;
  far_scan.emplace_back(100.0F, 100.0F, 100.0F, 1.0F);

  mslam::PointToPlaneRegistration registration(
      3, 3, 0.3F, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>());
  mslam::SlamState prior;
  prior.position = {0.1, 0.2, 0.3};
  prior.rotation = {0.01, 0.02, 0.03};
  const auto state = registration.Align(prior, map, far_scan);
  EXPECT_NEAR((state.position - prior.position).norm(), 0.0, 1e-12);
  EXPECT_NEAR((state.rotation - prior.rotation).norm(), 0.0, 1e-12);
}

TEST(PointToPlaneRegistration, IsReusableAcrossAlignCalls) {
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(test::sampleRoom(400.0F, 1));
  mslam::PointToPlaneRegistration registration(
      10, 5, 0.5F, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>());

  const Eigen::Affine3d first = mslam::toAffine(0.04, 0.0, 0.0, 0, 0, 0.02);
  mslam::PointCloud scan_a = test::sampleRoom(150.0F, 2, 2.5F);
  mslam::transformCloud(first.inverse(), scan_a);
  const auto state_a = registration.Align(mslam::SlamState{}, map, scan_a);

  // A second registration against a changed map must not see cached normals
  // from the first one.
  map.clear();
  mslam::PointCloud shifted_room = test::sampleRoom(400.0F, 1);
  mslam::transformCloud(mslam::toAffine(0.0, 0.0, 0.0, 0, 0, 0.0),
                        shifted_room);
  map.addScan(shifted_room);
  mslam::PointCloud scan_b = test::sampleRoom(150.0F, 2, 2.5F);
  const Eigen::Affine3d second = mslam::toAffine(-0.03, 0.02, 0.0, 0, 0, -0.01);
  mslam::transformCloud(second.inverse(), scan_b);
  const auto state_b = registration.Align(mslam::SlamState{}, map, scan_b);

  EXPECT_NEAR(state_a.position.x(), 0.04, 5e-3);
  EXPECT_NEAR(state_b.position.x(), -0.03, 5e-3);
  EXPECT_NEAR(state_b.rotation.z(), -0.01, 2e-3);
}

std::shared_ptr<spdlog::logger>
capturingLogger(std::ostringstream &out, spdlog::level::level_enum level) {
  auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(out);
  auto logger = std::make_shared<spdlog::logger>("registration_test", sink);
  logger->set_level(level);
  return logger;
}

mslam::PointCloud shiftedRoomScan() {
  mslam::PointCloud scan = test::sampleRoom(150.0F, 2, 2.5F);
  mslam::transformCloud(mslam::toAffine(0.03, 0.0, 0.0, 0, 0, 0.0).inverse(),
                        scan);
  return scan;
}

// The optimizer telemetry is only collected when debug logging is on.
TEST(PointToPlaneRegistration, OptimizerObserverIsAttachedOnlyForDebugLogging) {
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(test::sampleRoom(400.0F, 1));
  const auto scan = shiftedRoomScan();

  std::ostringstream info_out;
  mslam::PointToPlaneRegistration quiet(
      3, 3, 0.5F, capturingLogger(info_out, spdlog::level::info),
      std::make_shared<mslam::CorrespondenceFinder>());
  quiet.Align(mslam::SlamState{}, map, scan);
  EXPECT_EQ(info_out.str().find("linear system"), std::string::npos);
  EXPECT_TRUE(info_out.str().empty());

  std::ostringstream debug_out;
  mslam::PointToPlaneRegistration verbose(
      3, 3, 0.5F, capturingLogger(debug_out, spdlog::level::debug),
      std::make_shared<mslam::CorrespondenceFinder>());
  verbose.Align(mslam::SlamState{}, map, scan);
  EXPECT_NE(debug_out.str().find("linear system"), std::string::npos);
  EXPECT_NE(debug_out.str().find("Registration Iteration"), std::string::npos);
}

TEST(IcpWorkspace, PlaneConstraintsHoldSourceNormalAndPlaneOffset) {
  // A map that is the plane z = 0.5, sampled densely.
  mslam::VoxelHashMap map(0.1F, 5);
  mslam::PointCloud plane;
  std::mt19937 rng(4);
  std::uniform_real_distribution<float> uniform(-1.0F, 1.0F);
  for (int i = 0; i < 4000; ++i) {
    plane.emplace_back(uniform(rng), uniform(rng), 0.5F, 1.0F);
  }
  map.addScan(plane);

  mslam::PointCloud scan;
  scan.emplace_back(0.2F, 0.1F, 0.52F, 1.0F);
  scan.emplace_back(50.0F, 50.0F, 50.0F, 1.0F); // no correspondence

  mslam::IcpWorkspace workspace(
      mslam::IcpParameters{3, 3, 0.2F}, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>());
  workspace.begin(map, scan, Eigen::Affine3d::Identity());
  ASSERT_EQ(workspace.findPlaneConstraints(map), 1U);

  const auto inputs = workspace.planeInputs();
  const auto offsets = workspace.planeOffsets();
  ASSERT_EQ(inputs.size(), 1U);
  ASSERT_EQ(offsets.size(), 1U);
  EXPECT_NEAR(inputs[0][0], 0.2, 1e-6);
  EXPECT_NEAR(inputs[0][1], 0.1, 1e-6);
  EXPECT_NEAR(inputs[0][2], 0.52, 1e-6);
  const Eigen::Vector3d normal = inputs[0].tail<3>();
  EXPECT_NEAR(normal.norm(), 1.0, 1e-9);
  EXPECT_NEAR(std::abs(normal.z()), 1.0, 1e-4);
  // normal . map_point with map_point on z = 0.5 (sign follows the normal).
  EXPECT_NEAR(offsets[0], normal.z() * 0.5, 1e-3);

  // Moving the source moves the constraint's source point; resetting rebuilds
  // it from the scan.
  workspace.moveSource(mslam::toAffine(0.0, 0.0, 0.01, 0.0, 0.0, 0.0));
  EXPECT_NEAR(workspace.source()[0].z, 0.53F, 1e-6F);
  workspace.resetSource(Eigen::Affine3d::Identity());
  EXPECT_NEAR(workspace.source()[0].z, 0.52F, 1e-6F);
}

// The fit of a pose to the constraints already found: the residual of a
// constraint is `offset - normal . (delta * source_point)`.
TEST(IcpWorkspace, FitAfterEvaluatesTheCurrentConstraintsAtAMovedSource) {
  mslam::VoxelHashMap map(0.1F, 5);
  mslam::PointCloud plane;
  std::mt19937 rng(4);
  std::uniform_real_distribution<float> uniform(-1.0F, 1.0F);
  for (int i = 0; i < 4000; ++i) {
    plane.emplace_back(uniform(rng), uniform(rng), 0.5F, 1.0F);
  }
  map.addScan(plane);

  mslam::PointCloud scan;
  scan.emplace_back(0.2F, 0.1F, 0.52F, 1.0F);
  scan.emplace_back(-0.3F, 0.2F, 0.53F, 1.0F);
  scan.emplace_back(50.0F, 50.0F, 50.0F, 1.0F); // no correspondence

  mslam::IcpWorkspace workspace(
      mslam::IcpParameters{3, 3, 0.2F}, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>());
  workspace.begin(map, scan, Eigen::Affine3d::Identity());

  // Nothing found yet: nothing to evaluate.
  EXPECT_FALSE(workspace.fitAfter(Eigen::Affine3d::Identity()).valid);

  ASSERT_EQ(workspace.findPlaneConstraints(map), 2U);
  const auto fit = workspace.fitAfter(Eigen::Affine3d::Identity());
  ASSERT_TRUE(fit.valid);
  EXPECT_EQ(fit.matched, 2U);
  EXPECT_EQ(fit.points, 3U);
  EXPECT_NEAR(fit.matchedFraction(), 2.0 / 3.0, 1e-12);
  // The points are 0.02 and 0.03 m above the plane: rms = sqrt((4e-4 +
  // 9e-4)/2).
  EXPECT_NEAR(fit.rms_m, std::sqrt(6.5e-4), 1e-3);

  // Moving the source down by 0.025 m leaves +-0.005 m.
  const auto moved =
      workspace.fitAfter(mslam::toAffine(0.0, 0.0, -0.025, 0.0, 0.0, 0.0));
  EXPECT_NEAR(moved.rms_m, 0.005, 1e-3);
  // Moving it onto the plane (z by -0.02 and a bit more for the other point
  // is not possible with one shift) is better than not moving it.
  EXPECT_LT(moved.rms_m, fit.rms_m);
  // Evaluating does not move the source cloud.
  EXPECT_NEAR(workspace.source()[0].z, 0.52F, 1e-6F);
}

// measureFit() evaluates the constraints it builds with fitAfter(identity): the
// RMS of `offset - normal . source_point` over them. Not compared bit for bit:
// the compiler may fuse the two loops' multiply-adds differently.
TEST(IcpWorkspace, MeasureFitIsTheRmsOfTheFreshConstraints) {
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(test::sampleRoom(400.0F, 1));
  mslam::IcpWorkspace workspace(
      mslam::IcpParameters{3, 3, 0.3F}, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>());

  std::mt19937 rng(9);
  std::uniform_real_distribution<double> small(-0.05, 0.05);
  for (unsigned trial = 0; trial < 20; ++trial) {
    const mslam::PointCloud scan = test::sampleRoom(100.0F, 2 + trial, 2.5F);
    const Eigen::Affine3d pose = mslam::toAffine(
        small(rng), small(rng), small(rng), small(rng), small(rng), small(rng));
    const auto fit = mslam::measureFit(workspace, map, scan, pose);

    double sum_squares = 0.0;
    const auto inputs = workspace.planeInputs();
    const auto offsets = workspace.planeOffsets();
    for (std::size_t i = 0; i < offsets.size(); ++i) {
      const double residual =
          offsets[i] - inputs[i].tail<3>().dot(inputs[i].head<3>());
      sum_squares += residual * residual;
    }
    ASSERT_GT(offsets.size(), 500U);
    EXPECT_TRUE(fit.valid);
    EXPECT_EQ(fit.points, scan.size());
    EXPECT_EQ(fit.matched, offsets.size());
    const double rms =
        std::sqrt(sum_squares / static_cast<double>(offsets.size()));
    EXPECT_NEAR(fit.rms_m, rms, 1e-12 * rms);
  }
}

// The fit of the final pose, found by the registration itself.
TEST(PointToPlaneRegistration, ReportsTheFitOfItsFinalPose) {
  const Eigen::Affine3d truth =
      mslam::toAffine(0.04, 0.03, -0.02, 0.01, 0.008, -0.02);
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(test::sampleRoom(400.0F, 1));
  mslam::PointCloud scan = test::sampleRoom(150.0F, 2, 2.5F);
  mslam::transformCloud(truth.inverse(), scan);

  mslam::PointToPlaneRegistration registration(
      10, 5, 0.5F, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>());
  EXPECT_FALSE(registration.lastFit().valid); // before the first Align

  registration.Align(mslam::SlamState{}, map, scan);
  const auto &fit = registration.lastFit();
  ASSERT_TRUE(fit.valid);
  EXPECT_EQ(fit.points, scan.size());
  EXPECT_GT(fit.matchedFraction(), 0.9);
  EXPECT_LE(fit.matched, fit.points);
  // The scan lies on the map's planes: what is left is the normals' noise.
  EXPECT_LT(fit.rms_m, 5e-3);

  // No correspondence: no fit, and the next Align starts afresh.
  mslam::PointCloud far_scan;
  far_scan.emplace_back(100.0F, 100.0F, 100.0F, 1.0F);
  registration.Align(mslam::SlamState{}, map, far_scan);
  EXPECT_FALSE(registration.lastFit().valid);
}

bool sameBits(const Eigen::Vector3d &a, const Eigen::Vector3d &b) {
  for (int i = 0; i < 3; ++i) {
    if (std::bit_cast<std::uint64_t>(a[i]) !=
        std::bit_cast<std::uint64_t>(b[i])) {
      return false;
    }
  }
  return true;
}

// The parallel search and normal estimation must not change a single bit of
// the result: the integration gates compare poses to the last digit.
TEST(PointToPlaneRegistration, ParallelAlignMatchesSequentialBitForBit) {
  if (!mslam::ParallelExecutor::available()) {
    GTEST_SKIP() << "built without TBB";
  }
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(test::sampleRoom(400.0F, 1));
  // Two consecutive Align calls, so the reuse of buffers and caches is covered.
  const Eigen::Affine3d first = mslam::toAffine(0.04, -0.02, 0.01, 0, 0, 0.02);
  const Eigen::Affine3d second =
      mslam::toAffine(-0.03, 0.02, 0.0, 0.01, 0, -0.01);
  mslam::PointCloud scan_a = test::sampleRoom(150.0F, 2, 2.5F);
  mslam::transformCloud(first.inverse(), scan_a);
  mslam::PointCloud scan_b = test::sampleRoom(150.0F, 3, 2.5F);
  mslam::transformCloud(second.inverse(), scan_b);
  ASSERT_GT(scan_a.size(), 1000U);

  const auto executor = std::make_shared<const mslam::ParallelExecutor>(4);
  mslam::PointToPlaneRegistration sequential(
      10, 5, 0.5F, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>());
  mslam::PointToPlaneRegistration parallel(
      10, 5, 0.5F, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>(executor), executor);

  for (const auto *scan : {&scan_a, &scan_b}) {
    const auto expected = sequential.Align(mslam::SlamState{}, map, *scan);
    const auto actual = parallel.Align(mslam::SlamState{}, map, *scan);
    EXPECT_TRUE(sameBits(actual.position, expected.position))
        << actual.position.transpose() << " vs "
        << expected.position.transpose();
    EXPECT_TRUE(sameBits(actual.rotation, expected.rotation))
        << actual.rotation.transpose() << " vs "
        << expected.rotation.transpose();
  }
}

// Bit equality of two constraint sets (source and normal, then offset).
bool sameConstraints(const mslam::IcpWorkspace &a,
                     const mslam::IcpWorkspace &b) {
  const auto inputs_a = a.planeInputs();
  const auto inputs_b = b.planeInputs();
  const auto offsets_a = a.planeOffsets();
  const auto offsets_b = b.planeOffsets();
  if (inputs_a.size() != inputs_b.size() ||
      offsets_a.size() != offsets_b.size() ||
      inputs_a.size() != offsets_a.size()) {
    return false;
  }
  for (std::size_t i = 0; i < inputs_a.size(); ++i) {
    for (int k = 0; k < 6; ++k) {
      if (std::bit_cast<std::uint64_t>(inputs_a[i][k]) !=
          std::bit_cast<std::uint64_t>(inputs_b[i][k])) {
        return false;
      }
    }
    if (std::bit_cast<std::uint64_t>(offsets_a[i]) !=
        std::bit_cast<std::uint64_t>(offsets_b[i])) {
      return false;
    }
  }
  return true;
}

mslam::IcpWorkspace
makeWorkspace(const std::shared_ptr<const mslam::ParallelExecutor> &executor) {
  return mslam::IcpWorkspace(
      mslam::IcpParameters{3, 3, 0.5F}, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>(executor), executor);
}

// The normal cache lives across begin() while the map's content version does:
// the second registration of the same scan finds every normal already cached
// and gives the same constraints; a change of the map drops it.
TEST(IcpWorkspace, KeepsTheNormalCacheWhileTheMapIsUnchanged) {
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(test::sampleRoom(400.0F, 1));
  mslam::PointCloud scan = test::sampleRoom(150.0F, 2, 2.5F);
  mslam::transformCloud(mslam::toAffine(0.02, -0.01, 0.0, 0, 0, 0.01).inverse(),
                        scan);

  auto workspace = makeWorkspace(nullptr);
  auto fresh = makeWorkspace(nullptr);
  workspace.begin(map, scan, Eigen::Affine3d::Identity());
  ASSERT_GT(workspace.findPlaneConstraints(map), 1000U);
  const auto first = workspace.normalCacheStatistics();
  EXPECT_EQ(first.begins, 1U);
  EXPECT_EQ(first.kept, 0U);
  EXPECT_EQ(first.resets, 1U);
  EXPECT_GT(first.entries, 1000U);
  EXPECT_GT(first.bytes, first.entries * 32U);

  // Same map, same version: nothing is recomputed, nothing changes.
  workspace.begin(map, scan, Eigen::Affine3d::Identity());
  EXPECT_EQ(workspace.normalCacheStatistics().kept, 1U);
  EXPECT_EQ(workspace.normalCacheStatistics().entries, first.entries);
  ASSERT_GT(workspace.findPlaneConstraints(map), 1000U);
  EXPECT_EQ(workspace.normalCacheStatistics().entries, first.entries);
  fresh.begin(map, scan, Eigen::Affine3d::Identity());
  fresh.findPlaneConstraints(map);
  EXPECT_TRUE(sameConstraints(workspace, fresh));

  // Inserting points drops it (the content changed).
  mslam::PointCloud more;
  more.emplace_back(2.05F, 2.05F, 2.05F, 1.0F);
  ASSERT_EQ(map.addScan(more).size(), 1U);
  workspace.begin(map, scan, Eigen::Affine3d::Identity());
  const auto after_insert = workspace.normalCacheStatistics();
  EXPECT_EQ(after_insert.kept, 1U);
  EXPECT_EQ(after_insert.resets, 2U);
  EXPECT_EQ(after_insert.entries, 0U);

  // Another map (even with the same content) drops it.
  workspace.findPlaneConstraints(map);
  mslam::VoxelHashMap other(0.1F, 5);
  other.addScan(test::sampleRoom(400.0F, 1));
  other.addScan(more);
  workspace.begin(other, scan, Eigen::Affine3d::Identity());
  EXPECT_EQ(workspace.normalCacheStatistics().resets, 3U);
  EXPECT_EQ(workspace.normalCacheStatistics().entries, 0U);

  // The cap, checked at begin() only: with the cache above it, dropped.
  workspace.findPlaneConstraints(other);
  ASSERT_GT(workspace.normalCacheStatistics().entries, 1000U);
  workspace.setMaxCachedNormals(1000);
  EXPECT_EQ(workspace.maxCachedNormals(), 1000U);
  workspace.begin(other, scan, Eigen::Affine3d::Identity());
  const auto capped = workspace.normalCacheStatistics();
  EXPECT_EQ(capped.over_cap, 1U);
  EXPECT_EQ(capped.entries, 0U);
  EXPECT_EQ(capped.begins, 5U);
  EXPECT_EQ(capped.kept + capped.resets + capped.over_cap, capped.begins);
}

TEST(IcpWorkspace, TheDefaultCapIsKMaxCachedNormals) {
  auto workspace = makeWorkspace(nullptr);
  EXPECT_EQ(workspace.maxCachedNormals(),
            mslam::IcpWorkspace::kMaxCachedNormals);
}

// The kept cache and the cap change no bit: scan after scan against a frozen
// map, a workspace that keeps its cache gives the constraints of one that is
// new each time, and so does a registration (same poses to the last bit), at
// one and at four threads.
class KeptNormalCache : public ::testing::TestWithParam<unsigned> {};

TEST_P(KeptNormalCache, GivesTheResultsOfAFreshWorkspaceEveryScan) {
  const unsigned threads = GetParam();
  std::shared_ptr<const mslam::ParallelExecutor> executor;
  if (threads > 1) {
    if (!mslam::ParallelExecutor::available()) {
      GTEST_SKIP() << "built without TBB";
    }
    executor = std::make_shared<const mslam::ParallelExecutor>(threads);
  }
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(test::sampleRoom(400.0F, 1));
  map.freeze();

  std::vector<mslam::PointCloud> scans;
  for (unsigned i = 0; i < 4; ++i) {
    const Eigen::Affine3d truth = mslam::toAffine(
        0.03 * (i + 1), -0.02 * i, 0.01, 0.005 * i, 0.0, 0.01 * (i + 1));
    scans.push_back(test::sampleRoom(150.0F, 2 + i, 2.5F));
    mslam::transformCloud(truth.inverse(), scans.back());
  }

  // Constraints, over several rounds per scan (moveSource between them).
  auto kept = makeWorkspace(executor);
  for (const auto &scan : scans) {
    auto fresh = makeWorkspace(executor);
    kept.begin(map, scan, Eigen::Affine3d::Identity());
    fresh.begin(map, scan, Eigen::Affine3d::Identity());
    for (int round = 0; round < 3; ++round) {
      ASSERT_EQ(kept.findPlaneConstraints(map),
                fresh.findPlaneConstraints(map));
      EXPECT_TRUE(sameConstraints(kept, fresh)) << "round " << round;
      const auto step = mslam::toAffine(0.004, -0.002, 0.001, 0, 0, 0.002);
      kept.moveSource(step);
      fresh.moveSource(step);
    }
  }
  EXPECT_EQ(kept.normalCacheStatistics().kept, scans.size() - 1);

  // The registration itself, with the cap on as well.
  mslam::PointToPlaneRegistration persistent(
      10, 5, 0.5F, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>(executor), executor);
  for (const auto &scan : scans) {
    mslam::PointToPlaneRegistration newly_built(
        10, 5, 0.5F, silentLogger(),
        std::make_shared<mslam::CorrespondenceFinder>(executor), executor);
    const auto expected = newly_built.Align(mslam::SlamState{}, map, scan);
    const auto actual = persistent.Align(mslam::SlamState{}, map, scan);
    EXPECT_TRUE(sameBits(actual.position, expected.position))
        << actual.position.transpose() << " vs "
        << expected.position.transpose();
    EXPECT_TRUE(sameBits(actual.rotation, expected.rotation));
  }
  const auto statistics = persistent.normalCacheStatistics();
  EXPECT_EQ(statistics.kept, scans.size() - 1);
  EXPECT_EQ(statistics.resets, 1U);
}

INSTANTIATE_TEST_SUITE_P(Threads, KeptNormalCache, ::testing::Values(1U, 4U));

// A scan whose every fifth point sits 0.12 m off its surface (a changed
// scene): the least-squares fit is pulled by them, a robust loss much less.
mslam::PointCloud scanWithMovedPoints(const Eigen::Affine3d &truth) {
  mslam::PointCloud scan = test::sampleRoom(150.0F, 2, 2.5F);
  mslam::transformCloud(truth.inverse(), scan);
  for (std::size_t i = 0; i < scan.size(); i += 5) {
    scan[i].x += 0.12F;
  }
  return scan;
}

double positionError(const mslam::SlamState &state, const Eigen::Affine3d &t) {
  return (state.position - t.translation()).norm();
}

TEST(PointToPlaneRegistration, NoRobustLossIsBitIdenticalToNeverSettingOne) {
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(test::sampleRoom(400.0F, 1));
  const Eigen::Affine3d truth = mslam::toAffine(0.04, -0.02, 0.01, 0, 0, 0.02);
  mslam::PointCloud scan = test::sampleRoom(150.0F, 2, 2.5F);
  mslam::transformCloud(truth.inverse(), scan);

  mslam::PointToPlaneRegistration plain(
      10, 5, 0.5F, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>());
  mslam::PointToPlaneRegistration none(
      10, 5, 0.5F, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>());
  none.setRobustLoss(mslam::RobustLossKind::None, 0.0);

  for (int call = 0; call < 2; ++call) {
    const auto expected = plain.Align(mslam::SlamState{}, map, scan);
    const auto actual = none.Align(mslam::SlamState{}, map, scan);
    EXPECT_TRUE(sameBits(actual.position, expected.position));
    EXPECT_TRUE(sameBits(actual.rotation, expected.rotation));
  }
}

TEST(PointToPlaneRegistration, ARobustLossLimitsThePullOfMovedPoints) {
  mslam::VoxelHashMap map(0.1F, 5);
  map.addScan(test::sampleRoom(400.0F, 1));
  const Eigen::Affine3d truth = mslam::toAffine(0.04, -0.02, 0.01, 0, 0, 0.02);
  const mslam::PointCloud scan = scanWithMovedPoints(truth);

  mslam::PointToPlaneRegistration plain(
      10, 5, 0.5F, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>());
  const double plain_error =
      positionError(plain.Align(mslam::SlamState{}, map, scan), truth);

  for (const auto kind :
       {mslam::RobustLossKind::Huber, mslam::RobustLossKind::Cauchy}) {
    // The loss is also attached to a registration that already solved once.
    mslam::PointToPlaneRegistration robust(
        10, 5, 0.5F, silentLogger(),
        std::make_shared<mslam::CorrespondenceFinder>());
    robust.Align(mslam::SlamState{}, map, scan);
    robust.setRobustLoss(kind, 0.02);
    const double robust_error =
        positionError(robust.Align(mslam::SlamState{}, map, scan), truth);
    EXPECT_LT(robust_error, plain_error)
        << "loss kind " << static_cast<int>(kind);
  }
}

TEST(PointToPlaneRegistration, ARobustLossNeedsAPositiveFiniteScale) {
  mslam::PointToPlaneRegistration registration(
      10, 5, 0.5F, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>());
  for (const double scale : {0.0, -0.1, std::numeric_limits<double>::infinity(),
                             std::numeric_limits<double>::quiet_NaN()}) {
    EXPECT_THROW(
        registration.setRobustLoss(mslam::RobustLossKind::Huber, scale),
        std::invalid_argument);
  }
  EXPECT_NO_THROW(registration.setRobustLoss(mslam::RobustLossKind::None, 0.0));
}

// Point-to-point: each correspondence is three constraints whose normals are
// the axes, and no normal is estimated, so isolated map points will do.
TEST(IcpWorkspace, PointToPointConstraintsAreThreeAxisRowsPerCorrespondence) {
  mslam::VoxelHashMap map(0.1F, 5);
  mslam::PointCloud targets;
  targets.emplace_back(0.21F, 0.12F, 0.53F, 1.0F);
  targets.emplace_back(1.21F, -0.42F, 0.33F, 1.0F);
  map.addScan(targets);

  mslam::PointCloud scan;
  scan.emplace_back(0.2F, 0.1F, 0.5F, 1.0F);
  scan.emplace_back(50.0F, 50.0F, 50.0F, 1.0F); // no correspondence
  scan.emplace_back(1.25F, -0.4F, 0.3F, 1.0F);

  mslam::IcpWorkspace workspace(
      mslam::IcpParameters{3, 3, 0.2F, mslam::RegistrationMetric::PointToPoint},
      silentLogger(), std::make_shared<mslam::CorrespondenceFinder>());
  workspace.begin(map, scan, Eigen::Affine3d::Identity());
  ASSERT_EQ(workspace.findPlaneConstraints(map), 6U);
  EXPECT_EQ(workspace.normalCacheStatistics().entries, 0U);
  EXPECT_EQ(workspace.timings().normals.count(), 0);

  const auto inputs = workspace.planeInputs();
  const auto offsets = workspace.planeOffsets();
  const auto &correspondences = workspace.correspondences();
  ASSERT_EQ(correspondences.size(), 2U);
  ASSERT_EQ(offsets.size(), 3 * correspondences.size());

  double squared_distances = 0.0;
  double squared_residuals = 0.0;
  for (std::size_t i = 0; i < correspondences.size(); ++i) {
    const auto &[source, target] = correspondences[i];
    const Eigen::Vector3d p(source.x, source.y, source.z);
    const Eigen::Vector3d q(target.x, target.y, target.z);
    squared_distances += (q - p).squaredNorm();
    for (int axis = 0; axis < 3; ++axis) {
      const std::size_t row = 3 * i + static_cast<std::size_t>(axis);
      EXPECT_EQ(Eigen::Vector3d(inputs[row].head<3>()), p);
      EXPECT_EQ(Eigen::Vector3d(inputs[row].tail<3>()),
                Eigen::Vector3d::Unit(axis));
      EXPECT_EQ(offsets[row], q[axis]);
      const double residual =
          offsets[row] - inputs[row].tail<3>().dot(inputs[row].head<3>());
      squared_residuals += residual * residual;
    }
  }
  EXPECT_NEAR(squared_residuals, squared_distances, 1e-15);

  // matched counts points, rms is that of the 3D distances; the information
  // counts the constraints.
  const auto fit = workspace.fitAfter(Eigen::Affine3d::Identity());
  ASSERT_TRUE(fit.valid);
  EXPECT_EQ(fit.matched, 2U);
  EXPECT_EQ(fit.points, 3U);
  EXPECT_NEAR(fit.matchedFraction(), 2.0 / 3.0, 1e-12);
  EXPECT_NEAR(fit.rms_m, std::sqrt(squared_distances / 2.0), 1e-12);
  const auto information =
      workspace.informationAfter(Eigen::Affine3d::Identity());
  EXPECT_EQ(information.count, 6U);
  EXPECT_NEAR(information.chi2, squared_distances, 1e-15);
}

// The map is the scan itself, so the offset is recovered to the point where
// every point meets its own copy.
TEST(PointToPlaneRegistration, ThePointMetricRecoversAKnownOffset) {
  const mslam::PointCloud room = test::sampleRoom(100.0F, 1);
  mslam::VoxelHashMap map(0.1F, 100);
  map.addScan(room);
  const Eigen::Affine3d truth =
      mslam::toAffine(0.01, -0.008, 0.006, 0, 0, 0.004);
  mslam::PointCloud scan = room;
  mslam::transformCloud(truth.inverse(), scan);

  mslam::PointToPlaneRegistration registration(
      30, 5, 0.3F, silentLogger(),
      std::make_shared<mslam::CorrespondenceFinder>(), nullptr, nullptr,
      mslam::RegistrationMetric::PointToPoint);
  const auto state = registration.Align(mslam::SlamState{}, map, scan);

  EXPECT_NEAR(state.position.x(), 0.01, 1e-3);
  EXPECT_NEAR(state.position.y(), -0.008, 1e-3);
  EXPECT_NEAR(state.position.z(), 0.006, 1e-3);
  EXPECT_NEAR(state.rotation.z(), 0.004, 5e-4);
  const auto &fit = registration.lastFit();
  ASSERT_TRUE(fit.valid);
  EXPECT_LE(fit.matched, fit.points);
  EXPECT_GT(fit.matchedFraction(), 0.99);
  EXPECT_LT(fit.rms_m, 2e-3);
}

} // namespace
