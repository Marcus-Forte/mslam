// The decision of an initial alignment on hand-made results.
#include "mslam/slam/localization/AlignmentDecision.hh"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

namespace {

using namespace mslam;

AlignmentResult result(double x, double rms, std::size_t matched,
                       bool plausible) {
  AlignmentResult out;
  out.fine.pose.translation().x() = x;
  out.fine.fit.valid = true;
  out.fine.fit.rms_m = rms;
  out.fine.fit.matched = matched;
  out.fine.fit.points = 2000;
  out.plausible = plausible;
  // Well constrained in every direction.
  out.information = Matrix6d::Identity() * 0.5 * static_cast<double>(matched);
  return out;
}

InitialAlignment alignmentOf(std::vector<AlignmentResult> results) {
  InitialAlignment out;
  out.results = std::move(results);
  return out;
}

TEST(AlignmentDecision, DistinctPosesByDistanceOrByAngle) {
  const Eigen::Affine3d origin = Eigen::Affine3d::Identity();
  Eigen::Affine3d moved = origin;
  moved.translation().x() = 0.3;
  Eigen::Affine3d turned = origin;
  turned.rotate(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()));
  EXPECT_TRUE(distinctPoses(origin, moved, 0.25, 0.2));
  EXPECT_FALSE(distinctPoses(origin, moved, 0.35, 0.2));
  EXPECT_TRUE(distinctPoses(origin, turned, 0.25, 0.2));
  EXPECT_FALSE(distinctPoses(origin, turned, 0.25, 0.4));
}

TEST(AlignmentDecision, TheBestIsThePlausibleResultWithTheLowestRms) {
  const std::vector<AlignmentResult> results{
      result(0.0, 0.001, 10, false), result(1.0, 0.02, 1500, true),
      result(2.0, 0.01, 1200, true), result(3.0, 0.01, 1900, true)};
  EXPECT_EQ(bestAlignment(results), 2U); // a tie goes to the earlier one
}

TEST(AlignmentDecision, WithoutAPlausibleResultTheMostMatchesWin) {
  const std::vector<AlignmentResult> results{result(0.0, 0.01, 10, false),
                                             result(1.0, 0.05, 30, false),
                                             result(2.0, 0.001, 30, false)};
  EXPECT_EQ(bestAlignment(results), 1U);
}

TEST(AlignmentDecision, TheRunnerUpIsPlausibleAndElsewhere) {
  const std::vector<AlignmentResult> results{
      result(0.0, 0.01, 1500, true), result(0.1, 0.011, 1500, true),
      result(2.0, 0.005, 1500, false), result(3.0, 0.03, 1500, true),
      result(4.0, 0.02, 1500, true)};
  EXPECT_EQ(runnerUpAlignment(results, 0, 0.25, 0.2), std::optional(4UL));
  EXPECT_FALSE(runnerUpAlignment(results, 0, 10.0, 0.2).has_value());
}

TEST(AlignmentDecision, UniquenessRatioWithAnExactBest) {
  EXPECT_DOUBLE_EQ(uniquenessRatio(0.01, 0.02), 2.0);
  EXPECT_EQ(uniquenessRatio(0.0, 0.02),
            std::numeric_limits<double>::infinity());
  EXPECT_EQ(uniquenessRatio(0.0, 0.0), 1.0);
}

TEST(AlignmentDecision, DegeneracyIsTheSmallestEigenvaluePerMatch) {
  Matrix6d information = Matrix6d::Zero();
  information.diagonal() << 50.0, 20.0, 30.0, 400.0, 100.0, 200.0;
  const AlignmentDegeneracy degeneracy = alignmentDegeneracy(information, 100);
  EXPECT_DOUBLE_EQ(degeneracy.eigenvalues[0], 20.0);
  EXPECT_DOUBLE_EQ(degeneracy.eigenvalues[5], 400.0);
  EXPECT_DOUBLE_EQ(degeneracy.translation_information, 0.2);
  EXPECT_DOUBLE_EQ(degeneracy.rotation_information, 1.0);
}

TEST(AlignmentDecision, TheChecksRunInTheirOrder) {
  const InitialAlignerParameters p;
  auto none = alignmentOf({result(0.0, 0.0, 0, false)});
  EXPECT_EQ(decideAlignment(none, p), AlignmentReason::NoConvergence);
  EXPECT_TRUE(none.has_pose);
  EXPECT_FALSE(none.has_information);

  auto few = alignmentOf({result(0.0, 0.5, 10, false)});
  EXPECT_EQ(decideAlignment(few, p), AlignmentReason::TooFewMatches);

  auto fraction = alignmentOf({result(0.0, 0.5, 1100, false)});
  EXPECT_EQ(decideAlignment(fraction, p), AlignmentReason::LowMatchedFraction);

  // Bad in every way below: the first failing check names the reason.
  auto rms = alignmentOf(
      {result(0.0, 0.04, 1800, true), result(2.0, 0.04, 1800, true)});
  rms.results[0].information.setZero();
  EXPECT_EQ(decideAlignment(rms, p), AlignmentReason::HighRms);

  auto ambiguous = alignmentOf(
      {result(0.0, 0.01, 1800, true), result(2.0, 0.012, 1800, true)});
  ambiguous.results[0].information.setZero();
  EXPECT_EQ(decideAlignment(ambiguous, p), AlignmentReason::Ambiguous);
  EXPECT_DOUBLE_EQ(ambiguous.uniqueness, 0.012 / 0.01);

  auto flat = alignmentOf(
      {result(0.0, 0.01, 1800, true), result(2.0, 0.02, 1800, true)});
  flat.results[0].information.setZero();
  EXPECT_EQ(decideAlignment(flat, p), AlignmentReason::Degenerate);

  auto good = alignmentOf(
      {result(2.0, 0.02, 1800, true), result(0.0, 0.01, 1800, true)});
  EXPECT_EQ(decideAlignment(good, p), AlignmentReason::Accepted);
  EXPECT_EQ(good.pose.translation().x(), 0.0);
  ASSERT_TRUE(good.runner_up.has_value());
  EXPECT_EQ(good.runner_up->pose.translation().x(), 2.0);
  EXPECT_TRUE(good.has_information);
}

} // namespace
