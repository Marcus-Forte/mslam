// runIcpRounds(): when the loop ends and what it reports, with a scripted
// solve step instead of an optimizer.

#include "SyntheticScene.hh"

#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/CorrespondenceFinder.hh"
#include "mslam/slam/Transform.hh"
#include "mslam/slam/registration/IcpRounds.hh"

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>
#include <vector>

namespace {

class IcpRounds : public ::testing::Test {
protected:
  static std::shared_ptr<spdlog::logger> silentLogger() {
    auto logger = spdlog::default_logger();
    logger->set_level(spdlog::level::off);
    return logger;
  }

  void SetUp() override { map_.addScan(test::sampleRoom(400.0F, 1)); }

  /// Runs at most @p rounds rounds; round i moves the pose by step(i) along z.
  template <class Step> mslam::IcpOutcome run(int rounds, Step step) {
    mslam::IcpWorkspace workspace(
        mslam::IcpParameters{rounds, 1, 0.3F}, silentLogger(),
        std::make_shared<mslam::CorrespondenceFinder>());
    return mslam::runIcpRounds(
        workspace, map_, scan_, Eigen::Affine3d::Identity(),
        [&](const Eigen::Affine3d &before) {
          return Eigen::Affine3d(
              mslam::toAffine(0.0, 0.0, step(solved_++), 0.0, 0.0, 0.0) *
              before);
        },
        [&](int round) { rounds_seen_.push_back(round); });
  }

  mslam::VoxelHashMap map_{0.1F, 5};
  mslam::PointCloud scan_ = test::sampleRoom(100.0F, 2, 2.5F);
  int solved_ = 0;
  std::vector<int> rounds_seen_;
};

TEST_F(IcpRounds, RunsEveryRoundWhileThePoseMoves) {
  const auto outcome = run(6, [](int) { return 1e-3; });
  EXPECT_EQ(solved_, 6);
  EXPECT_EQ(rounds_seen_, (std::vector<int>{0, 1, 2, 3, 4, 5}));
  EXPECT_FALSE(outcome.unmatched);
  EXPECT_NEAR(outcome.pose.translation().z(), 6e-3, 1e-12);
  EXPECT_TRUE(outcome.report.first_round.valid);
  EXPECT_NEAR(outcome.report.first_round.translation_m, 1e-3, 1e-12);
  EXPECT_NEAR(outcome.report.first_round.rotation_rad, 0.0, 1e-12);
  EXPECT_TRUE(outcome.report.fit.valid);
  EXPECT_EQ(outcome.report.fit.points, scan_.size());
  EXPECT_TRUE(outcome.report.trust.noise_estimated);
}

TEST_F(IcpRounds, EndsAfterTheFourthNegligibleStep) {
  run(20, [](int) { return 0.0; });
  EXPECT_EQ(solved_, 4);
}

// The negligible steps need not be consecutive.
TEST_F(IcpRounds, CountsEveryNegligibleStep) {
  run(20, [](int i) { return i % 2 == 0 ? 1e-3 : 0.0; });
  EXPECT_EQ(solved_, 8);
}

// The second round finds nothing: the first round's pose and increment stay,
// the constraints of the first round are gone, so there is no fit.
TEST_F(IcpRounds, ARoundWithoutConstraintsEndsTheLoopWithoutAFit) {
  const auto outcome = run(5, [](int) { return 100.0; });
  EXPECT_EQ(solved_, 1);
  EXPECT_TRUE(outcome.unmatched);
  EXPECT_NEAR(outcome.pose.translation().z(), 100.0, 1e-12);
  EXPECT_TRUE(outcome.report.first_round.valid);
  EXPECT_FALSE(outcome.report.fit.valid);
  EXPECT_FALSE(outcome.report.trust.noise_estimated);
}

TEST_F(IcpRounds, NoRoundsReportsNothing) {
  const auto outcome = run(0, [](int) { return 1.0; });
  EXPECT_EQ(solved_, 0);
  EXPECT_FALSE(outcome.unmatched);
  EXPECT_FALSE(outcome.report.first_round.valid);
  EXPECT_FALSE(outcome.report.fit.valid);
  EXPECT_TRUE(outcome.pose.isApprox(Eigen::Affine3d::Identity()));
}

} // namespace
