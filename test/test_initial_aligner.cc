// InitialAligner on synthetic rooms: random samples of planar surfaces, a map
// from one sampling and a window from another, so the data are noise-free but
// not identical. The sensor frame of a window is the room seen from the truth
// pose.
#include "mslam/map/LocalizationMap.hh"
#include "mslam/slam/ImuMath.hh"
#include "mslam/slam/Transform.hh"
#include "mslam/slam/localization/InitialAligner.hh"
#include "mslam/utils/Parallel.hh"

#include <Eigen/Dense>
#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include <cmath>
#include <memory>
#include <numbers>
#include <random>
#include <vector>

namespace {

using namespace mslam;

constexpr double kPi = std::numbers::pi;
constexpr double kGravity = 9.80665;

std::shared_ptr<spdlog::logger> silentLogger() {
  auto logger = spdlog::default_logger();
  logger->set_level(spdlog::level::off);
  return logger;
}

double radians(double degrees) { return degrees * kPi / 180.0; }

// --- scenes --------------------------------------------------------------

// A rectangle: origin + a * u + b * v, a and b in [0, 1].
struct Patch {
  Eigen::Vector3d origin, u, v;
};

void addBox(std::vector<Patch> &patches, const Eigen::Vector3d &low,
            const Eigen::Vector3d &high) {
  const Eigen::Vector3d d = high - low;
  const Eigen::Vector3d x(d.x(), 0, 0), y(0, d.y(), 0), z(0, 0, d.z());
  patches.push_back({low, x, y});     // bottom
  patches.push_back({low + z, x, y}); // top
  patches.push_back({low, x, z});
  patches.push_back({low + y, x, z});
  patches.push_back({low, y, z});
  patches.push_back({low + x, y, z});
}

// The six faces of an empty room [0, w] x [0, d] x [0, h].
std::vector<Patch> emptyRoom(double w, double d, double h) {
  std::vector<Patch> patches;
  addBox(patches, {0, 0, 0}, {w, d, h});
  return patches;
}

// An asymmetric room: a rectangle with an obstacle in one corner and a
// shelf on the opposite wall, so no rotation of the room maps it to itself.
std::vector<Patch> asymmetricRoom() {
  std::vector<Patch> patches = emptyRoom(6.0, 4.0, 2.5);
  addBox(patches, {4.2, 0.4, 0.0}, {5.4, 1.6, 1.4});
  addBox(patches, {0.0, 2.6, 0.8}, {0.5, 3.8, 1.2});
  return patches;
}

// Two long walls, a floor and a ceiling: nothing constrains x.
std::vector<Patch> corridor() {
  const double length = 20.0, half_width = 1.25, height = 2.5;
  return {
      {{-length / 2, -half_width, 0}, {length, 0, 0}, {0, 0, height}},
      {{-length / 2, half_width, 0}, {length, 0, 0}, {0, 0, height}},
      {{-length / 2, -half_width, 0}, {length, 0, 0}, {0, 2 * half_width, 0}},
      {{-length / 2, -half_width, height},
       {length, 0, 0},
       {0, 2 * half_width, 0}},
  };
}

// Random points on the patches, @p density per square metre, in the map frame.
std::vector<Eigen::Vector3d> sample(const std::vector<Patch> &patches,
                                    double density, unsigned seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  std::vector<Eigen::Vector3d> points;
  for (const Patch &patch : patches) {
    const double area = patch.u.cross(patch.v).norm();
    const auto count = static_cast<std::size_t>(area * density);
    for (std::size_t i = 0; i < count; ++i) {
      points.push_back(patch.origin + unit(rng) * patch.u +
                       unit(rng) * patch.v);
    }
  }
  return points;
}

PointCloud toCloud(const std::vector<Eigen::Vector3d> &points) {
  PointCloud cloud;
  cloud.reserve(points.size());
  for (const auto &p : points) {
    cloud.emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()),
                       static_cast<float>(p.z()), 100.0F);
  }
  return cloud;
}

struct Scene {
  std::vector<Patch> patches;
  LocalizationMap map;
};

LocalizationMapParameters mapParameters() {
  LocalizationMapParameters parameters;
  parameters.voxel_size = 0.1F;
  parameters.max_points_per_voxel = 5;
  // One voxel, as `map.search_radius` is in the integration configs and
  // what bench_align and the pipeline use: the fine ICP and the fresh fit see
  // correspondences out to about 0.1 to 0.17 m, whatever `init_fine_gate` says.
  parameters.search_radius = 1;
  parameters.coarse = CoarseMapParameters{0.25F, 8, 4};
  return parameters;
}

Scene makeScene(std::vector<Patch> patches, double density = 250.0,
                int search_radius = 1) {
  auto cloud =
      std::make_shared<const PointCloud>(toCloud(sample(patches, density, 1)));
  LocalizationMapParameters parameters = mapParameters();
  parameters.search_radius = search_radius;
  return {std::move(patches), LocalizationMap::forStartup({cloud}, parameters)};
}

// The scenes are built once: the maps are the expensive part.
const Scene &room() {
  static const Scene scene = makeScene(asymmetricRoom());
  return scene;
}
// The same room with a fine map whose radius matches the 0.3 m gate (3
// voxels), for the one test that shows what the radius of 1 costs.
const Scene &roomWideRadius() {
  static const Scene scene = makeScene(asymmetricRoom(), 250.0, 3);
  return scene;
}
const Scene &square() {
  static const Scene scene = makeScene(emptyRoom(6.0, 6.0, 2.5));
  return scene;
}
const Scene &hall() {
  static const Scene scene = makeScene(corridor(), 150.0);
  return scene;
}

// A bare floor: nothing constrains x, y or the heading.
const Scene &flatGround() {
  static const Scene scene =
      makeScene({{{-6, -6, 0}, {12, 0, 0}, {0, 12, 0}}}, 150.0);
  return scene;
}

// What a sensor at @p pose sees of the scene: another sampling, in the sensor
// frame.
PointCloud windowAt(const Scene &scene, const Eigen::Affine3d &pose,
                    double density = 70.0, unsigned seed = 7) {
  const Eigen::Affine3d inverse = pose.inverse();
  std::vector<Eigen::Vector3d> points = sample(scene.patches, density, seed);
  for (auto &p : points) {
    p = inverse * p;
  }
  return toCloud(points);
}

Eigen::Affine3d levelPose(double x, double y, double z, double heading) {
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  pose.linear() =
      Eigen::AngleAxisd(heading, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  pose.translation() = Eigen::Vector3d(x, y, z);
  return pose;
}

// The accelerometer's reading at rest: the world's up in the body frame.
Eigen::Vector3d specificForceOf(const Eigen::Affine3d &pose) {
  return pose.linear().transpose() * Eigen::Vector3d(0, 0, kGravity);
}

AlignmentHint hintAt(double x, double y, double z, double heading,
                     double position_sigma, double heading_sigma) {
  AlignmentHint hint;
  hint.pose = {x, y, z, heading};
  hint.position_sigma = position_sigma;
  hint.heading_sigma = heading_sigma;
  return hint;
}

InitialAlignerParameters testParameters() {
  InitialAlignerParameters parameters; // the config's defaults
  parameters.min_matches = 1000;
  return parameters;
}

// Fewer ICP rounds than the default 30, where the test checks the search and
// not the last millimetre: the hint is within a few degrees of a candidate.
InitialAlignerParameters shortIcpParameters() {
  InitialAlignerParameters parameters = testParameters();
  parameters.reg_iterations = 12;
  return parameters;
}

struct PoseError {
  double translation_m;
  double rotation_deg;
};

PoseError errorOf(const Eigen::Affine3d &found, const Eigen::Affine3d &truth) {
  const Eigen::Matrix3d relative = found.linear().transpose() * truth.linear();
  return {(found.translation() - truth.translation()).norm(),
          Eigen::AngleAxisd(relative).angle() * 180.0 / kPi};
}

void expectAtTruth(const InitialAlignment &result,
                   const Eigen::Affine3d &truth) {
  ASSERT_TRUE(result.has_pose);
  const PoseError error = errorOf(result.pose, truth);
  EXPECT_LT(error.translation_m, 0.02);
  EXPECT_LT(error.rotation_deg, 0.5);
}

// The rule of the whole suite: a pose that is accepted is the truth.
void expectNeverAcceptedWrong(const InitialAlignment &result,
                              const Eigen::Affine3d &truth) {
  if (result.accepted()) {
    expectAtTruth(result, truth);
  }
}

} // namespace

// --- the search grids ------------------------------------------------------

TEST(AlignmentGrid, HeadingCountsAndOrder) {
  const double step = 0.5236;
  const auto count = [&](double sigma) {
    return alignmentHeadings(0.0, sigma, step, 1000)->size();
  };
  EXPECT_EQ(count(0.0), 1U);
  EXPECT_EQ(count(0.26), 1U); // 0.26 <= step / 2
  EXPECT_EQ(count(0.5), 3U);
  EXPECT_EQ(count(1.0), 5U); // m = ceil((1 - 0.2618) / 0.5236) = 2
}

TEST(AlignmentGrid, HeadingsAreCenteredInTheOrderZeroPlusMinus) {
  const double step = 0.5;
  const auto headings = *alignmentHeadings(1.0, 1.0, step, 100);
  // m = ceil((1 - 0.25) / 0.5) = 2: 1, 1.5, 0.5, 2, 0 (5 headings, no wrap).
  ASSERT_EQ(headings.size(), 5U);
  EXPECT_DOUBLE_EQ(headings[0], 1.0);
  EXPECT_DOUBLE_EQ(headings[1], 1.5);
  EXPECT_DOUBLE_EQ(headings[2], 0.5);
  EXPECT_DOUBLE_EQ(headings[3], 2.0);
  EXPECT_DOUBLE_EQ(headings[4], 0.0);
}

TEST(AlignmentGrid, AFullSweepIsTheCircleInEqualSteps) {
  const auto headings = *alignmentHeadings(0.3, kPi, 0.5236, 100);
  ASSERT_EQ(headings.size(), 12U); // ceil(2 pi / 0.5236 - 1e-9)
  for (std::size_t k = 0; k < headings.size(); ++k) {
    EXPECT_NEAR(headings[k], 0.3 + 2.0 * kPi * static_cast<double>(k) / 12.0,
                1e-12);
  }
  // Wide enough that the one-sided ring count reaches the circle.
  EXPECT_EQ(alignmentHeadings(0.0, 100.0, 0.5236, 100)->size(), 12U);
  // A step that divides the circle exactly does not get an extra heading.
  EXPECT_EQ(alignmentHeadings(0.0, kPi, kPi / 2.0, 100)->size(), 4U);
}

TEST(AlignmentGrid, TooManyHeadingsGiveNothing) {
  EXPECT_FALSE(alignmentHeadings(0.0, kPi, 0.01, 100).has_value());
  EXPECT_FALSE(alignmentHeadings(0.0, 1e12, 0.01, 100).has_value());
  EXPECT_TRUE(alignmentHeadings(0.0, kPi, 0.01, 1000).has_value());
  EXPECT_THROW(alignmentHeadings(0.0, kPi, 0.0, 100), std::invalid_argument);
  EXPECT_THROW(alignmentHeadings(0.0, -1.0, 0.5, 100), std::invalid_argument);
  EXPECT_THROW(alignmentHeadings(std::nan(""), 1.0, 0.5, 100),
               std::invalid_argument);
}

TEST(AlignmentGrid, OffsetCountsAndOrder) {
  EXPECT_EQ(alignmentOffsets(0.0, 1.0, 100)->size(), 1U);
  EXPECT_EQ(alignmentOffsets(0.5, 1.0, 100)->size(), 1U); // sigma <= step / 2
  EXPECT_EQ(alignmentOffsets(1.0, 1.0, 100)->size(), 1U); // radius 0.5
  EXPECT_EQ(alignmentOffsets(1.5, 1.0, 100)->size(), 5U); // radius 1
  // Radius 1.5: the centre, 4 at 1 and 4 diagonals at 1.414.
  const auto offsets = *alignmentOffsets(2.0, 1.0, 100);
  ASSERT_EQ(offsets.size(), 9U);
  const std::vector<Eigen::Vector2d> expected = {{0, 0},  {1, 0},   {0, 1},
                                                 {-1, 0}, {0, -1},  {1, 1},
                                                 {-1, 1}, {-1, -1}, {1, -1}};
  for (std::size_t i = 0; i < expected.size(); ++i) {
    EXPECT_EQ(offsets[i], expected[i]) << i;
  }
}

TEST(AlignmentGrid, OffsetsScaleWithTheStepAndStayInsideTheDisc) {
  const auto offsets = *alignmentOffsets(3.0, 0.5, 1000);
  ASSERT_FALSE(offsets.empty());
  EXPECT_EQ(offsets.front(), Eigen::Vector2d::Zero());
  double last_radius = 0.0;
  for (const auto &offset : offsets) {
    EXPECT_LE(offset.norm(), 2.75 + 1e-9);
    EXPECT_GE(offset.norm(), last_radius - 1e-12);
    last_radius = offset.norm();
    EXPECT_NEAR(std::remainder(offset.x(), 0.5), 0.0, 1e-12);
  }
  // Every lattice point of the disc, once.
  std::size_t inside = 0;
  for (int i = -10; i <= 10; ++i) {
    for (int j = -10; j <= 10; ++j) {
      inside += std::hypot(i, j) * 0.5 <= 2.75 + 1e-9 ? 1U : 0U;
    }
  }
  EXPECT_EQ(offsets.size(), inside);
}

TEST(AlignmentGrid, TooManyOffsetsGiveNothingAndAHugeSigmaDoesNotHang) {
  EXPECT_FALSE(alignmentOffsets(100.0, 1.0, 100).has_value());
  EXPECT_FALSE(alignmentOffsets(1e12, 1.0, 100).has_value());
  EXPECT_FALSE(alignmentOffsets(2.0, 1.0, 8).has_value()); // 9 > 8
  EXPECT_TRUE(alignmentOffsets(2.0, 1.0, 9).has_value());
  EXPECT_THROW(alignmentOffsets(1.0, 0.0, 100), std::invalid_argument);
}

TEST(SearchRadiusForGate, IsTheCeilingWithATolerance) {
  EXPECT_EQ(searchRadiusForGate(0.3, 0.1).voxels, 3); // 3.0000000000000004
  EXPECT_EQ(searchRadiusForGate(1.0, 0.25).voxels, 4);
  EXPECT_EQ(searchRadiusForGate(0.3, 0.25).voxels, 2);
  EXPECT_FALSE(searchRadiusForGate(1.0, 0.25).clamped);
  // At least one voxel, at most the map's limit.
  EXPECT_EQ(searchRadiusForGate(0.01, 0.25).voxels, 1);
  EXPECT_FALSE(searchRadiusForGate(0.01, 0.25).clamped);
  const SearchRadius clamped = searchRadiusForGate(1.0, 0.1);
  EXPECT_EQ(clamped.voxels, VoxelHashMap::kMaxAdjacentVoxels);
  EXPECT_TRUE(clamped.clamped);
  EXPECT_EQ(clamped.wanted, 10.0);
}

TEST(InitialAlignerParametersTest, BadParametersAreRefused) {
  const auto refused = [](auto change) {
    InitialAlignerParameters parameters;
    change(parameters);
    try {
      InitialAligner aligner(parameters, silentLogger(), 1);
    } catch (const std::invalid_argument &) {
      return true;
    }
    return false;
  };
  EXPECT_TRUE(refused([](auto &p) { p.coarse_gate = 0.0; }));
  EXPECT_TRUE(refused([](auto &p) { p.fine_voxel = std::nan(""); }));
  EXPECT_TRUE(refused([](auto &p) { p.heading_step = -1.0; }));
  EXPECT_TRUE(refused([](auto &p) { p.reg_iterations = 0; }));
  EXPECT_TRUE(refused([](auto &p) { p.max_candidates = 0; }));
  EXPECT_FALSE(refused([](auto &) {}));
}

TEST(InitialAlignerParametersTest, FollowTheLocalizationBlock) {
  LocalizationParameters loc;
  EXPECT_EQ(InitialAlignerParameters::fromLocalization(loc).coarse_gate,
            loc.init_coarse_gate);
  loc.init_coarse_resolution = 0.4;
  loc.init_coarse_max_points_per_voxel = 4;
  loc.init_coarse_gate = 2.0;
  loc.init_coarse_voxel = 0.2;
  loc.init_fine_gate = 0.4;
  loc.init_fine_voxel = 0.1;
  loc.init_reg_iterations = 12;
  loc.init_optimizer_iterations = 3;
  loc.init_heading_step = 0.3;
  loc.init_position_step = 0.75;
  loc.init_max_candidates = 50;
  loc.init_refine_candidates = 2;
  loc.init_max_refinements = 5;
  loc.init_separation_distance = 0.5;
  loc.init_separation_angle = 0.3;
  loc.init_uniqueness_ratio = 2.5;
  loc.init_min_matches = 77;
  loc.init_min_matched_fraction = 0.9;
  loc.init_max_rms = 0.01;
  loc.init_min_translation_information = 0.11;
  loc.init_min_rotation_information = 0.22;
  const auto p = InitialAlignerParameters::fromLocalization(loc);
  EXPECT_EQ(p.coarse_resolution, 0.4);
  EXPECT_EQ(p.coarse_max_points_per_voxel, 4U);
  EXPECT_EQ(p.coarse_gate, 2.0);
  EXPECT_EQ(p.coarse_voxel, 0.2);
  EXPECT_EQ(p.fine_gate, 0.4);
  EXPECT_EQ(p.fine_voxel, 0.1);
  EXPECT_EQ(p.reg_iterations, 12);
  EXPECT_EQ(p.optimizer_iterations, 3);
  EXPECT_EQ(p.heading_step, 0.3);
  EXPECT_EQ(p.position_step, 0.75);
  EXPECT_EQ(p.max_candidates, 50U);
  EXPECT_EQ(p.refine_candidates, 2U);
  EXPECT_EQ(p.max_refinements, 5U);
  EXPECT_EQ(p.separation_distance, 0.5);
  EXPECT_EQ(p.separation_angle, 0.3);
  EXPECT_EQ(p.uniqueness_ratio, 2.5);
  EXPECT_EQ(p.min_matches, 77U);
  EXPECT_EQ(p.min_matched_fraction, 0.9);
  EXPECT_EQ(p.max_rms, 0.01);
  EXPECT_EQ(p.min_translation_information, 0.11);
  EXPECT_EQ(p.min_rotation_information, 0.22);

  const auto coarse = coarseMapParameters(p, *silentLogger());
  EXPECT_EQ(coarse.voxel_size, 0.4F);
  EXPECT_EQ(coarse.max_points_per_voxel, 4U);
  EXPECT_EQ(coarse.search_radius, 5); // 2.0 / 0.4
}

// --- the basin ---------------------------------------------------------------

TEST(InitialAligner, AcceptsAHintInsideTheBasin) {
  const Eigen::Affine3d truth = levelPose(1.8, 2.3, 1.2, 0.3);
  const PointCloud window = windowAt(room(), truth);
  InitialAligner aligner(testParameters(), silentLogger(), 1);

  struct Hint {
    double dx, dy, heading_error_deg;
  };
  // The corners of the window: 0.5 m and 15 degrees.
  for (const Hint hint : {Hint{0.35, -0.35, 15.0}, Hint{-0.5, 0.0, -15.0}}) {
    const auto result =
        aligner.align(room().map.map(), room().map.coarseMap(), window,
                      specificForceOf(truth),
                      hintAt(1.8 + hint.dx, 2.3 + hint.dy, 1.2,
                             0.3 + radians(hint.heading_error_deg), 0.5, 0.26));
    EXPECT_EQ(result.reason, AlignmentReason::Accepted)
        << toString(result.reason) << " for " << hint.dx << " " << hint.dy
        << " " << hint.heading_error_deg;
    expectAtTruth(result, truth);
    EXPECT_EQ(result.candidate_count, 1U);
    EXPECT_GE(result.fit.matchedFraction(), 0.8);
    EXPECT_LT(result.fit.rms_m, 0.03);
    EXPECT_FALSE(result.runner_up.has_value());
    EXPECT_TRUE(std::isinf(result.uniqueness));
    EXPECT_TRUE(result.has_information);
    EXPECT_GT(result.times.total_ms, 0.0);
  }
}

TEST(InitialAligner, RejectsAHintOutsideTheBasin) {
  const Eigen::Affine3d truth = levelPose(1.8, 2.3, 1.2, 0.3);
  const PointCloud window = windowAt(room(), truth);
  InitialAligner aligner(testParameters(), silentLogger(), 1);
  // A heading window of one candidate, and a hint far outside what the ICP
  // can undo. This noise-free room converges from 90 degrees, so its basin is
  // wider than the +-15 degrees measured on the real recording; from 105 and
  // 120 degrees it ends in a wrong pose that the matched fraction rejects.
  // (Around 180 degrees, with the one-voxel fine map of these tests, the
  // half-turned room is a false accept: 93 % matched at 20 mm RMS. See the
  // next test.)
  for (const double error_deg : {120.0, -120.0}) {
    const auto result = aligner.align(
        room().map.map(), room().map.coarseMap(), window,
        specificForceOf(truth),
        hintAt(1.8, 2.3, 1.2, 0.3 + radians(error_deg), 0.5, 0.26));
    EXPECT_FALSE(result.accepted()) << error_deg;
    expectNeverAcceptedWrong(result, truth);
  }
}

TEST(InitialAligner,
     ThePlaceAlikeMinimumIsRejectedWhenTheFineMapReachesTheGate) {
  const Eigen::Affine3d truth = levelPose(1.8, 2.3, 1.2, 0.3);
  const Scene &wide = roomWideRadius();
  InitialAlignerParameters parameters = testParameters();
  parameters.reg_iterations = 10;
  InitialAligner aligner(parameters, silentLogger(), 1);
  // 180 degrees off ends in the room turned by half a revolution, 95 % matched.
  // With a fine map of radius 3 its RMS (35.6 mm) is above the 0.03 gate. With
  // the radius of 1 that the configs use, the same hint is accepted at the
  // wrong pose (93 % matched at 20 mm RMS): the radius, not the aligner's
  // logic, decides this, and it is an input to the radius decision of Step
  // 0b / 4d.
  const auto result =
      aligner.align(wide.map.map(), wide.map.coarseMap(), windowAt(wide, truth),
                    specificForceOf(truth),
                    hintAt(1.8, 2.3, 1.2, 0.3 + radians(180.0), 0.5, 0.26));
  EXPECT_FALSE(result.accepted()) << toString(result.reason);
  expectNeverAcceptedWrong(result, truth);
  EXPECT_EQ(result.reason, AlignmentReason::HighRms);
}

TEST(InitialAligner, FindsTheHeadingWhenTheSweepIsFull) {
  const Eigen::Affine3d truth = levelPose(1.8, 2.3, 1.2, 0.3);
  const PointCloud window = windowAt(room(), truth);
  InitialAligner aligner(shortIcpParameters(), silentLogger(), 1);
  const auto result = aligner.align(
      room().map.map(), room().map.coarseMap(), window, specificForceOf(truth),
      hintAt(1.8, 2.3, 1.2, 0.3 + radians(150.0), 0.5, kPi));
  EXPECT_EQ(result.reason, AlignmentReason::Accepted)
      << toString(result.reason);
  expectAtTruth(result, truth);
  EXPECT_EQ(result.candidate_count, 12U);
  EXPECT_GE(result.distinct_results, 1U);
  EXPECT_LE(result.coarse_refinements, 6U);
  // The scores are all reported, and exactly the refined ones are marked.
  ASSERT_EQ(result.candidates.size(), 12U);
  std::size_t refined = 0;
  for (const auto &candidate : result.candidates) {
    refined += candidate.refined ? 1U : 0U;
  }
  EXPECT_EQ(refined, result.coarse_refinements);
  // The sweep h0 + 30 deg * k contains the true heading (h0 + 210 deg), and
  // the candidate at it was one of those refined.
  bool truth_refined = false;
  for (const auto &candidate : result.candidates) {
    if (std::abs(std::remainder(candidate.heading - 0.3, 2.0 * kPi)) <
        radians(1.0)) {
      truth_refined = truth_refined || candidate.refined;
    }
  }
  EXPECT_TRUE(truth_refined);
}

TEST(InitialAligner,
     ASymmetricRoomIsUniqueAcrossASearchOfPositionsAndHeadings) {
  const Eigen::Affine3d truth = levelPose(1.8, 2.3, 1.2, -2.0);
  const PointCloud window = windowAt(room(), truth);
  InitialAligner aligner(shortIcpParameters(), silentLogger(), 1);
  // 5 headings (sigma 1 at step 0.52) x 5 positions (sigma 1.5 at step 1):
  // the truth is 0.3 m and 0.5 rad from the nearest candidate.
  const auto result = aligner.align(room().map.map(), room().map.coarseMap(),
                                    window, specificForceOf(truth),
                                    hintAt(2.5, 2.3, 1.2, -1.5, 1.5, 1.0));
  expectNeverAcceptedWrong(result, truth);
  EXPECT_EQ(result.reason, AlignmentReason::Accepted)
      << toString(result.reason);
  EXPECT_EQ(result.candidate_count, 25U);
  if (result.runner_up) {
    EXPECT_GT(result.uniqueness, 1.5);
  }
}

// --- symmetry and degeneracy ---------------------------------------------

TEST(InitialAligner, ASquareRoomIsAmbiguousInsideTheSweep) {
  const Eigen::Affine3d truth = levelPose(3.0, 3.0, 1.2, 0.0);
  const PointCloud window = windowAt(square(), truth);
  InitialAligner aligner(shortIcpParameters(), silentLogger(), 1);
  const auto result = aligner.align(
      square().map.map(), square().map.coarseMap(), window,
      specificForceOf(truth), hintAt(3.0, 3.0, 1.2, 0.0, 0.0, kPi));
  EXPECT_EQ(result.reason, AlignmentReason::Ambiguous)
      << toString(result.reason);
  ASSERT_TRUE(result.runner_up.has_value());
  EXPECT_LE(result.uniqueness, 1.5);
  // The runner-up is the same room turned by a multiple of 90 degrees.
  const Eigen::Matrix3d relative =
      result.pose.linear().transpose() * result.runner_up->pose.linear();
  const double angle = Eigen::AngleAxisd(relative).angle() * 180.0 / kPi;
  const double to_quarter = std::abs(std::remainder(angle, 90.0));
  EXPECT_LT(to_quarter, 2.0) << angle;
  EXPECT_GT(angle, 45.0);
  // The pose it would have taken is one of the four, so it never counts as
  // an accepted wrong answer: nothing was accepted.
  EXPECT_FALSE(result.accepted());
}

TEST(InitialAligner, TheSymmetryOutsideTheWindowIsAKnownLimit) {
  const Eigen::Affine3d truth = levelPose(3.0, 3.0, 1.2, 0.0);
  const PointCloud window = windowAt(square(), truth);
  InitialAligner aligner(testParameters(), silentLogger(), 1);
  // A heading window of one candidate does not contain the other three
  // orientations of the room, so the result is accepted at the truth.
  const auto result = aligner.align(
      square().map.map(), square().map.coarseMap(), window,
      specificForceOf(truth), hintAt(3.0, 3.0, 1.2, 0.1, 0.0, 0.26));
  EXPECT_EQ(result.reason, AlignmentReason::Accepted)
      << toString(result.reason);
  expectAtTruth(result, truth);
}

TEST(InitialAligner, ACorridorIsDegenerate) {
  const Eigen::Affine3d truth = levelPose(0.0, 0.0, 1.2, 0.0);
  const PointCloud window = windowAt(hall(), truth, 50.0);
  InitialAligner aligner(testParameters(), silentLogger(), 1);
  const auto result = aligner.align(hall().map.map(), hall().map.coarseMap(),
                                    window, specificForceOf(truth),
                                    hintAt(0.0, 0.0, 1.2, 0.0, 0.0, 0.1));
  EXPECT_EQ(result.reason, AlignmentReason::Degenerate)
      << toString(result.reason);
  // Reported with the rejection: the pose and the figures that caused it.
  EXPECT_TRUE(result.has_pose);
  ASSERT_TRUE(result.has_information);
  EXPECT_LT(result.translation_information,
            testParameters().min_translation_information);
  // The x axis (along the corridor) carries almost nothing.
  EXPECT_LT(result.eigenvalues[0], 1e-3 * result.eigenvalues[5]);
  EXPECT_LE(result.translation_information, 1.0 / 3.0);
  EXPECT_FALSE(result.accepted());
}

TEST(InitialAligner, ABareFloorIsDegenerateInTranslationAndRotation) {
  const Eigen::Affine3d truth = levelPose(0.0, 0.0, 1.2, 0.0);
  InitialAligner aligner(testParameters(), silentLogger(), 1);
  const auto result =
      aligner.align(flatGround().map.map(), flatGround().map.coarseMap(),
                    windowAt(flatGround(), truth, 50.0), specificForceOf(truth),
                    hintAt(0.0, 0.0, 1.2, 0.0, 0.0, 0.1));
  EXPECT_EQ(result.reason, AlignmentReason::Degenerate)
      << toString(result.reason);
  ASSERT_TRUE(result.has_information);
  // Heading and the two horizontal translations are not observed at all.
  EXPECT_LT(result.translation_information, 1e-3);
  EXPECT_LT(result.rotation_information, 1e-3);
  EXPECT_LT(result.eigenvalues[2], 1e-3 * result.eigenvalues[5]);
}

TEST(InitialAligner, ARoomHasInformationInEveryAxis) {
  const Eigen::Affine3d truth = levelPose(1.8, 2.3, 1.2, 0.3);
  InitialAligner aligner(testParameters(), silentLogger(), 1);
  const auto result = aligner.align(
      room().map.map(), room().map.coarseMap(), windowAt(room(), truth),
      specificForceOf(truth), hintAt(1.8, 2.3, 1.2, 0.3, 0.0, 0.1));
  ASSERT_TRUE(result.has_information);
  for (std::size_t i = 1; i < result.eigenvalues.size(); ++i) {
    EXPECT_GE(result.eigenvalues[i], result.eigenvalues[i - 1]);
  }
  EXPECT_GT(result.eigenvalues[0], 0.0);
  EXPECT_GT(result.translation_information,
            testParameters().min_translation_information);
  EXPECT_LE(result.translation_information, 1.0 / 3.0 + 1e-9);
  EXPECT_GT(result.rotation_information,
            testParameters().min_rotation_information);
}

// --- orientation -----------------------------------------------------------

TEST(InitialAligner, ATiltedSensorAtANinetyDegreeHeadingIsFoundAtTheTruth) {
  // R = Rz(90 deg) Ry(20 deg) Rx(20 deg): a 20/20 deg tilt at a heading where
  // composing Euler angles with the accelerometer's roll and pitch would be
  // wrong by more than ten degrees.
  Eigen::Affine3d truth = Eigen::Affine3d::Identity();
  truth.linear() = (Eigen::AngleAxisd(radians(90.0), Eigen::Vector3d::UnitZ()) *
                    Eigen::AngleAxisd(radians(20.0), Eigen::Vector3d::UnitY()) *
                    Eigen::AngleAxisd(radians(20.0), Eigen::Vector3d::UnitX()))
                       .toRotationMatrix();
  truth.translation() = Eigen::Vector3d(1.8, 2.3, 1.2);
  ASSERT_NEAR(headingOf(truth.linear()), radians(90.0), 1e-12);

  InitialAligner aligner(testParameters(), silentLogger(), 1);
  const auto result = aligner.align(
      room().map.map(), room().map.coarseMap(), windowAt(room(), truth),
      specificForceOf(truth),
      hintAt(1.8 + 0.3, 2.3 - 0.2, 1.2, radians(90.0 + 10.0), 0.5, 0.26));
  EXPECT_EQ(result.reason, AlignmentReason::Accepted)
      << toString(result.reason);
  expectAtTruth(result, truth);
}

// --- the reasons ---------------------------------------------------------

namespace {

// Everything but the ICP decides these: a small room and a short run.
struct Fixture {
  Eigen::Affine3d truth = levelPose(1.8, 2.3, 1.2, 0.3);
  PointCloud window = windowAt(room(), truth);
  Eigen::Vector3d force = specificForceOf(truth);
  InitialAlignerParameters parameters = [] {
    // The hint is the truth in these tests, which check a reason, not an
    // accuracy under a hint error: a short ICP is enough.
    InitialAlignerParameters p = testParameters();
    p.reg_iterations = 10;
    return p;
  }();
};

} // namespace

TEST(InitialAlignerReasons, TooFewPointsComesFirst) {
  Fixture f;
  f.parameters.min_matches = 10000000;
  InitialAligner aligner(f.parameters, silentLogger(), 1);
  // Horizontal force and a huge search too: the point count is checked first.
  const auto result = aligner.align(room().map.map(), room().map.coarseMap(),
                                    f.window, Eigen::Vector3d(kGravity, 0, 0),
                                    hintAt(1.8, 2.3, 1.2, 0.3, 1e9, kPi));
  EXPECT_EQ(result.reason, AlignmentReason::TooFewPoints);
  EXPECT_FALSE(result.has_pose);
  EXPECT_EQ(result.coarse_refinements, 0U);
  EXPECT_GT(result.window_points, 0U);
  EXPECT_GT(result.fine_points, 0U);
  EXPECT_LT(result.coarse_points, result.fine_points);
  // An empty window is the same.
  const auto empty =
      aligner.align(room().map.map(), room().map.coarseMap(), PointCloud{},
                    f.force, hintAt(1.8, 2.3, 1.2, 0.3, 0.5, 0.26));
  EXPECT_EQ(empty.reason, AlignmentReason::TooFewPoints);
}

TEST(InitialAlignerReasons, NoGravityBeforeAnythingIsAligned) {
  Fixture f;
  InitialAligner aligner(f.parameters, silentLogger(), 1);
  // A specific force along the x axis (the sensor's x axis vertical: its
  // heading is undefined) and a huge search:
  // gravity is checked before the size of the search.
  const std::vector<Eigen::Vector3d> forces = {
      Eigen::Vector3d(kGravity, 0, 0), Eigen::Vector3d(-kGravity, 0, 0),
      Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(std::nan(""), 0, kGravity)};
  for (const Eigen::Vector3d &force : forces) {
    const auto result =
        aligner.align(room().map.map(), room().map.coarseMap(), f.window, force,
                      hintAt(1.8, 2.3, 1.2, 0.3, 1e6, kPi));
    EXPECT_EQ(result.reason, AlignmentReason::NoGravity);
    EXPECT_FALSE(result.has_pose);
    EXPECT_EQ(result.coarse_refinements, 0U);
    EXPECT_TRUE(result.candidates.empty());
  }
}

TEST(InitialAlignerReasons, SearchTooLargeAlignsNothing) {
  Fixture f;
  InitialAligner aligner(f.parameters, silentLogger(), 1);
  // 12 headings x 9 positions = 108 > 100.
  auto result =
      aligner.align(room().map.map(), room().map.coarseMap(), f.window, f.force,
                    hintAt(1.8, 2.3, 1.2, 0.3, 2.0, kPi));
  EXPECT_EQ(result.reason, AlignmentReason::SearchTooLarge);
  EXPECT_EQ(result.candidate_count, 108U);
  EXPECT_FALSE(result.has_pose);
  EXPECT_EQ(result.coarse_refinements, 0U);
  EXPECT_EQ(result.distinct_results, 0U);
  EXPECT_TRUE(result.candidates.empty());
  // Absurd sigmas are refused at once, not enumerated.
  result = aligner.align(room().map.map(), room().map.coarseMap(), f.window,
                         f.force, hintAt(1.8, 2.3, 1.2, 0.3, 1e12, 1e12));
  EXPECT_EQ(result.reason, AlignmentReason::SearchTooLarge);
  // One candidate over the limit is refused too.
  f.parameters.max_candidates = 107;
  InitialAligner smaller(f.parameters, silentLogger(), 1);
  EXPECT_EQ(smaller
                .align(room().map.map(), room().map.coarseMap(), f.window,
                       f.force, hintAt(1.8, 2.3, 1.2, 0.3, 2.0, kPi))
                .reason,
            AlignmentReason::SearchTooLarge);
}

TEST(InitialAlignerReasons, TheHintIsValidated) {
  Fixture f;
  InitialAligner aligner(f.parameters, silentLogger(), 1);
  const auto run = [&](const AlignmentHint &hint) {
    return aligner.align(room().map.map(), room().map.coarseMap(), f.window,
                         f.force, hint);
  };
  EXPECT_THROW(run(hintAt(std::nan(""), 0, 0, 0, 0.5, 0.26)),
               std::invalid_argument);
  EXPECT_THROW(run(hintAt(0, 0, 0, std::nan(""), 0.5, 0.26)),
               std::invalid_argument);
  EXPECT_THROW(run(hintAt(0, 0, 0, 0, -0.5, 0.26)), std::invalid_argument);
  EXPECT_THROW(run(hintAt(0, 0, 0, 0, 0.5, -0.26)), std::invalid_argument);
  EXPECT_THROW(
      run(hintAt(0, 0, 0, 0, std::numeric_limits<double>::infinity(), 0.26)),
      std::invalid_argument);
}

TEST(InitialAlignerReasons, NoOverlapIsNoConvergence) {
  Fixture f;
  InitialAligner aligner(f.parameters, silentLogger(), 1);
  // 100 m away from the map: not one correspondence within the gates.
  const auto result =
      aligner.align(room().map.map(), room().map.coarseMap(), f.window, f.force,
                    hintAt(101.8, 2.3, 1.2, 0.3, 0.0, 0.1));
  EXPECT_EQ(result.reason, AlignmentReason::NoConvergence);
  EXPECT_EQ(result.fit.matched, 0U);
  EXPECT_FALSE(result.accepted());
}

TEST(InitialAlignerReasons, MatchesAndFractionAreSeparateGates) {
  Fixture f;
  // Half of the window is far from any map point, so only about half of it
  // can match.
  PointCloud mixed = f.window;
  for (std::size_t i = 0; i < f.window.size(); ++i) {
    Point p = f.window[i];
    p.x += 80.0F;
    mixed.push_back(p);
  }
  std::size_t first_points = 0;
  std::size_t first_matched = 0;
  {
    InitialAlignerParameters parameters = f.parameters;
    parameters.min_matches = 200;
    InitialAligner aligner(parameters, silentLogger(), 1);
    const auto result =
        aligner.align(room().map.map(), room().map.coarseMap(), mixed, f.force,
                      hintAt(1.8, 2.3, 1.2, 0.3, 0.0, 0.1));
    EXPECT_GE(result.fit.matched, 200U);
    EXPECT_LT(result.fit.matchedFraction(), 0.8);
    EXPECT_EQ(result.reason, AlignmentReason::LowMatchedFraction);
    EXPECT_TRUE(result.has_pose);
    first_points = result.fit.points;
    first_matched = result.fit.matched;
  }
  {
    // Ask for more matches than the half that is there, but fewer points than
    // the whole window has.
    InitialAlignerParameters parameters = f.parameters;
    parameters.min_matches = first_points - 100;
    ASSERT_GT(parameters.min_matches, first_matched);
    InitialAligner aligner(parameters, silentLogger(), 1);
    const auto result =
        aligner.align(room().map.map(), room().map.coarseMap(), mixed, f.force,
                      hintAt(1.8, 2.3, 1.2, 0.3, 0.0, 0.1));
    EXPECT_EQ(result.reason, AlignmentReason::TooFewMatches);
    EXPECT_TRUE(result.has_pose);
  }
}

TEST(InitialAlignerReasons, ARmsAboveTheLimitIsRejected) {
  Fixture f;
  f.parameters.max_rms = 1e-7; // below what any sampling reaches
  InitialAligner aligner(f.parameters, silentLogger(), 1);
  const auto result =
      aligner.align(room().map.map(), room().map.coarseMap(), f.window, f.force,
                    hintAt(1.8, 2.3, 1.2, 0.3, 0.0, 0.1));
  EXPECT_EQ(result.reason, AlignmentReason::HighRms);
  expectAtTruth(result, f.truth); // the pose is still reported
  EXPECT_TRUE(result.has_information);
}

TEST(InitialAlignerReasons, ReasonNamesAreStable) {
  EXPECT_EQ(toString(AlignmentReason::Accepted), "accepted");
  EXPECT_EQ(toString(AlignmentReason::TooFewPoints), "too_few_points");
  EXPECT_EQ(toString(AlignmentReason::NoGravity), "no_gravity");
  EXPECT_EQ(toString(AlignmentReason::SearchTooLarge), "search_too_large");
  EXPECT_EQ(toString(AlignmentReason::NoConvergence), "no_convergence");
  EXPECT_EQ(toString(AlignmentReason::TooFewMatches), "too_few_matches");
  EXPECT_EQ(toString(AlignmentReason::LowMatchedFraction),
            "low_matched_fraction");
  EXPECT_EQ(toString(AlignmentReason::HighRms), "high_rms");
  EXPECT_EQ(toString(AlignmentReason::Ambiguous), "ambiguous");
  EXPECT_EQ(toString(AlignmentReason::Degenerate), "degenerate");
}

TEST(InitialAlignerCandidates, AreOrderedPositionMajorHeadingMinor) {
  Fixture f;
  f.parameters.max_refinements = 1; // the order is the point, not the ICP
  f.parameters.refine_candidates = 1;
  InitialAligner aligner(f.parameters, silentLogger(), 1);
  const auto result =
      aligner.align(room().map.map(), room().map.coarseMap(), f.window, f.force,
                    hintAt(1.8, 2.3, 1.2, 0.3, 2.0, 0.5));
  ASSERT_EQ(result.candidate_count, 27U); // 9 positions x 3 headings
  ASSERT_EQ(result.candidates.size(), 27U);
  const double step = 0.5236;
  const std::vector<double> heading_offsets = {0.0, step, -step};
  const auto positions = *alignmentOffsets(2.0, 1.0, 100);
  for (std::size_t p = 0; p < 9; ++p) {
    for (std::size_t h = 0; h < 3; ++h) {
      const auto &candidate = result.candidates[p * 3 + h];
      EXPECT_DOUBLE_EQ(candidate.heading, 0.3 + heading_offsets[h]);
      EXPECT_EQ(candidate.offset, positions[p]);
    }
  }
  // Exactly the best-scoring candidate was refined (the lowest index among
  // equals) and nothing else.
  std::size_t best = 0;
  for (std::size_t c = 1; c < 27; ++c) {
    if (result.candidates[c].score > result.candidates[best].score) {
      best = c;
    }
  }
  for (std::size_t c = 0; c < 27; ++c) {
    EXPECT_EQ(result.candidates[c].refined, c == best) << c;
  }
  EXPECT_EQ(result.coarse_refinements, 1U);
}

TEST(InitialAlignerCandidates, CountsFollowTheSigmas) {
  Fixture f;
  f.parameters.max_refinements = 1;
  f.parameters.refine_candidates = 1;
  InitialAligner aligner(f.parameters, silentLogger(), 1);
  const auto count = [&](double position_sigma, double heading_sigma) {
    return aligner
        .align(room().map.map(), room().map.coarseMap(), f.window, f.force,
               hintAt(1.8, 2.3, 1.2, 0.3, position_sigma, heading_sigma))
        .candidate_count;
  };
  EXPECT_EQ(count(0.5, 0.26), 1U);
  EXPECT_EQ(count(0.5, 0.5), 3U);
  EXPECT_EQ(count(0.5, kPi), 12U);
  EXPECT_EQ(count(2.0, 0.26), 9U);
  EXPECT_EQ(count(2.0, 0.5), 27U);
}

// --- determinism ---------------------------------------------------------

namespace {

void expectSameAlignment(const InitialAlignment &a, const InitialAlignment &b) {
  EXPECT_EQ(a.reason, b.reason);
  EXPECT_EQ(a.has_pose, b.has_pose);
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      EXPECT_EQ(a.pose.matrix()(row, col), b.pose.matrix()(row, col));
    }
  }
  EXPECT_EQ(a.fit.valid, b.fit.valid);
  EXPECT_EQ(a.fit.matched, b.fit.matched);
  EXPECT_EQ(a.fit.points, b.fit.points);
  EXPECT_EQ(a.fit.rms_m, b.fit.rms_m);
  EXPECT_EQ(a.uniqueness, b.uniqueness);
  EXPECT_EQ(a.runner_up.has_value(), b.runner_up.has_value());
  EXPECT_EQ(a.eigenvalues, b.eigenvalues);
  EXPECT_EQ(a.translation_information, b.translation_information);
  EXPECT_EQ(a.rotation_information, b.rotation_information);
  EXPECT_EQ(a.coarse_refinements, b.coarse_refinements);
  EXPECT_EQ(a.distinct_results, b.distinct_results);
  ASSERT_EQ(a.candidates.size(), b.candidates.size());
  for (std::size_t i = 0; i < a.candidates.size(); ++i) {
    EXPECT_EQ(a.candidates[i].score, b.candidates[i].score) << i;
    EXPECT_EQ(a.candidates[i].refined, b.candidates[i].refined) << i;
  }
  ASSERT_EQ(a.results.size(), b.results.size());
  for (std::size_t i = 0; i < a.results.size(); ++i) {
    EXPECT_EQ(a.results[i].candidate, b.results[i].candidate);
    EXPECT_EQ(a.results[i].fine.fit.rms_m, b.results[i].fine.fit.rms_m);
    EXPECT_EQ(a.results[i].fine.pose.matrix(), b.results[i].fine.pose.matrix());
  }
}

// Five headings and a short ICP: the scoring runs in parallel when it can, and
// the coarse stage, the fine stage and the decision all run.
InitialAlignerParameters determinismParameters() {
  InitialAlignerParameters parameters = testParameters();
  parameters.reg_iterations = 6;
  parameters.refine_candidates = 3;
  parameters.max_refinements = 4;
  return parameters;
}

InitialAlignment manyCandidatesRun(InitialAligner &aligner) {
  const Eigen::Affine3d truth = levelPose(1.8, 2.3, 1.2, 0.3);
  static const PointCloud window = windowAt(room(), truth);
  return aligner.align(room().map.map(), room().map.coarseMap(), window,
                       specificForceOf(truth),
                       hintAt(1.8, 2.3, 1.2, 1.0, 0.0, 1.0));
}

} // namespace

TEST(InitialAlignerDeterminism, TheSameCallTwiceGivesTheSameBits) {
  InitialAligner aligner(determinismParameters(), silentLogger(), 1);
  const auto first = manyCandidatesRun(aligner);
  const auto second = manyCandidatesRun(aligner);
  ASSERT_TRUE(first.has_pose);
  ASSERT_EQ(first.candidate_count, 5U);
  EXPECT_GE(first.distinct_results, 2U);
  expectSameAlignment(first, second);
  // A different call in between does not change it (the registrations keep
  // their solvers across calls).
  const Eigen::Affine3d other = levelPose(3.0, 1.0, 1.2, -1.0);
  aligner.align(room().map.map(), room().map.coarseMap(),
                windowAt(room(), other), specificForceOf(other),
                hintAt(3.0, 1.0, 1.2, -1.0, 0.0, 0.1));
  expectSameAlignment(first, manyCandidatesRun(aligner));
  // And a fresh object agrees.
  InitialAligner fresh(determinismParameters(), silentLogger(), 1);
  expectSameAlignment(first, manyCandidatesRun(fresh));
}

TEST(InitialAlignerDeterminism, OneThreadEqualsFour) {
  if (!ParallelExecutor::available()) {
    GTEST_SKIP() << "built without oneTBB";
  }
  InitialAligner one(determinismParameters(), silentLogger(), 1);
  InitialAligner four(determinismParameters(), silentLogger(), 4);
  expectSameAlignment(manyCandidatesRun(one), manyCandidatesRun(four));
  // Twice on the parallel one, too.
  expectSameAlignment(manyCandidatesRun(four), manyCandidatesRun(four));
}
