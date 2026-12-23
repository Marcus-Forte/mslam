#include "mslam/slam/posegraph/PoseGraphPublisher.hh"

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace {

// Writes down every call, in order.
class CallRecorder final : public mslam::ISlamOutput {
public:
  void updatePose(const mslam::Pose3D &) override { add("pose"); }
  void updateTransformedScan(mslam::PointCloud) override { add("scan"); }
  void updateMapIncrement(mslam::PointCloud increment) override {
    add("increment " + std::to_string(increment.size()));
  }
  void updateMapIncrement(
      std::shared_ptr<const mslam::PointCloud> increment) override {
    add("shared " + std::to_string(increment->size()));
  }
  void updateGraphStatus(const mslam::GraphStatus &status) override {
    add("status " + std::to_string(status.keyframes));
  }
  void reset() override { add("reset"); }
  void clearMap() override { add("clearMap"); }
  void resetKeyframes() override { add("resetKeyframes"); }
  void addKeyframe(std::uint64_t id, const Eigen::Affine3d &,
                   std::shared_ptr<const mslam::PointCloud>) override {
    add("keyframe " + std::to_string(id));
  }
  void updateKeyframePoses(std::uint64_t,
                           std::span<const Eigen::Affine3d> poses) override {
    add("table " + std::to_string(poses.size()));
  }

  /// The calls since the last take().
  std::vector<std::string> take() { return std::exchange(calls_, {}); }

private:
  void add(std::string call) { calls_.push_back(std::move(call)); }
  std::vector<std::string> calls_;
};

using Calls = std::vector<std::string>;

struct PublisherFixture {
  PublisherFixture() {
    parameters.synchronous = true;
    spdlog::default_logger()->set_level(spdlog::level::off);
  }

  mslam::PoseGraphPublisher make() {
    return mslam::PoseGraphPublisher(parameters, spdlog::default_logger(),
                                     output, background);
  }

  static std::shared_ptr<const mslam::PointCloud> cloud(std::size_t points) {
    return std::make_shared<const mslam::PointCloud>(
        points, mslam::Point{1.0F, 0.0F, 0.0F});
  }

  static void addScan(mslam::PoseGraphPublisher &publisher) {
    const mslam::PointCloud points{{1.0F, 0.0F, 0.0F}, {0.0F, 2.0F, 0.0F}};
    publisher.backend().onScan(1, Eigen::Affine3d::Identity(), points);
  }

  mslam::PoseGraphParameters parameters;
  CallRecorder output;
  mslam::PoseGraphPublisher::Clouds background;
};

TEST(PoseGraphPublisher, ANewOnePublishesNothingUntilThereIsAResult) {
  PublisherFixture f;
  auto publisher = f.make();

  EXPECT_FALSE(publisher.applyLatestResult());
  EXPECT_FALSE(publisher.corrected());
  EXPECT_TRUE(publisher.mapFromOdom().isApprox(Eigen::Affine3d::Identity()));
  EXPECT_TRUE(f.output.take().empty());
}

TEST(PoseGraphPublisher, EachSealedKeyframeIsSentOnce) {
  PublisherFixture f;
  auto publisher = f.make();
  f.addScan(publisher);
  publisher.backend().sealOpenKeyframe();

  EXPECT_FALSE(publisher.applyLatestResult());
  EXPECT_EQ(f.output.take(), (Calls{"keyframe 0", "status 1"}));
  EXPECT_FALSE(publisher.applyLatestResult());
  EXPECT_TRUE(f.output.take().empty());
}

TEST(PoseGraphPublisher, AForcedResendSendsTheBackgroundThenTheKeyframes) {
  PublisherFixture f;
  f.background = {PublisherFixture::cloud(5)};
  auto publisher = f.make();
  f.addScan(publisher);
  publisher.backend().sealOpenKeyframe();

  EXPECT_TRUE(publisher.applyLatestResult(true));
  EXPECT_EQ(f.output.take(), (Calls{"clearMap", "shared 5", "shared 2",
                                    "keyframe 0", "status 1"}));
}

TEST(PoseGraphPublisher, TheBackgroundKeyframesOffsetTheBackEndsIds) {
  PublisherFixture f;
  f.background = {PublisherFixture::cloud(5), PublisherFixture::cloud(3)};
  auto publisher = f.make();

  publisher.publishBackgroundKeyframes();
  EXPECT_EQ(publisher.backgroundKeyframes(), 2U);
  EXPECT_EQ(f.output.take(),
            (Calls{"resetKeyframes", "keyframe 0", "keyframe 1", "table 2"}));

  f.addScan(publisher);
  publisher.backend().sealOpenKeyframe();
  publisher.applyLatestResult();
  EXPECT_EQ(f.output.take(), (Calls{"keyframe 2", "status 1"}));
}

TEST(PoseGraphPublisher, ResetForgetsWhatWasSent) {
  PublisherFixture f;
  f.background = {PublisherFixture::cloud(5)};
  auto publisher = f.make();
  publisher.publishBackgroundKeyframes();
  f.output.take();

  publisher.reset();
  EXPECT_EQ(publisher.backgroundKeyframes(), 0U);
  EXPECT_EQ(f.output.take(), (Calls{"status 0"}));
}

TEST(PoseGraphPublisher, TheOriginKeyframeIsSealedAfterTheAskedNumberOfScans) {
  PublisherFixture f;
  auto publisher = f.make();
  publisher.sealOriginAfter(2);

  f.addScan(publisher);
  publisher.sealOriginIfDue();
  EXPECT_EQ(publisher.backend().sealedKeyframes(), 0U);
  f.addScan(publisher);
  publisher.sealOriginIfDue();
  EXPECT_EQ(publisher.backend().sealedKeyframes(), 1U);
  // Once only.
  f.addScan(publisher);
  publisher.sealOriginIfDue();
  EXPECT_EQ(publisher.backend().sealedKeyframes(), 1U);
}

} // namespace
