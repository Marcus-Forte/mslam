#include "mslam/slam/posegraph/PoseGraphLog.hh"

#include <gtest/gtest.h>
#include <spdlog/logger.h>
#include <spdlog/sinks/ostream_sink.h>

#include <memory>
#include <sstream>
#include <string>

namespace {

using namespace mslam;

Eigen::Affine3d at(double x) {
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  pose.translation().x() = x;
  return pose;
}

// Keyframe 1 sits at 1.0 m in odom and 1.1 m in the graph, with a loop edge
// back to keyframe 0 that measures 1.2 m.
PoseGraph graphWithALoop() {
  PoseGraph graph;
  graph.keyframes.resize(2);
  graph.keyframes[1].id = 1;
  graph.keyframes[1].stamp_ns = 2'000'000'000;
  graph.keyframes[1].pose = at(1.1);
  graph.keyframes[1].pose_odom = at(1.0);
  PoseEdge odometry;
  odometry.to = 1;
  odometry.measured = at(1.0);
  PoseEdge loop = odometry;
  loop.kind = EdgeKind::Loop;
  loop.measured = at(1.2);
  graph.edges = {odometry, loop};
  return graph;
}

struct CapturingLogger {
  std::ostringstream text;
  spdlog::logger logger{"capture",
                        std::make_shared<spdlog::sinks::ostream_sink_st>(text)};
  CapturingLogger() { logger.set_pattern("%v"); }
};

TEST(PoseGraphLog, MapOdomCorrectionMapsTheOdomPoseToTheGraphPose) {
  const PoseGraph graph = graphWithALoop();
  const Keyframe &keyframe = graph.keyframes[1];
  const Eigen::Affine3d mapped =
      mapOdomCorrection(keyframe) * keyframe.pose_odom;
  EXPECT_TRUE(mapped.isApprox(keyframe.pose, 1e-12));
}

TEST(PoseGraphLog, TheBaselineHoldsTheNewLoopEdgesAndThePosesBefore) {
  const PoseGraph graph = graphWithALoop();
  const OptimizationBaseline before = captureOptimizationBaseline(graph, 1);
  EXPECT_EQ(before.first_new_loop, 1U);
  ASSERT_EQ(before.loop_before.size(), 1U);
  EXPECT_NEAR(before.loop_before[0].translation_m, 0.1, 1e-12);
  ASSERT_EQ(before.poses_before.size(), 2U);
  EXPECT_EQ(before.poses_before[1].translation().x(), 1.1);
  EXPECT_NEAR(before.map_odom_before.translation().x(), 0.1, 1e-12);
}

TEST(PoseGraphLog, AKeyframeLineShowsTheMapPoseOnlyOnceTheMapMoved) {
  const PoseGraph graph = graphWithALoop();
  const SealedKeyframe sealed;
  CapturingLogger unmoved;
  logKeyframe(unmoved.logger, graph, sealed, false, 7);
  EXPECT_NE(unmoved.text.str().find("keyframe 1/2 @ 2.00 s"),
            std::string::npos);
  EXPECT_NE(unmoved.text.str().find("map = odom"), std::string::npos);
  EXPECT_NE(unmoved.text.str().find("from kf 0"), std::string::npos);
  EXPECT_NE(unmoved.text.str().find("(total 7)"), std::string::npos);
  CapturingLogger moved;
  logKeyframe(moved.logger, graph, sealed, true, 7);
  EXPECT_NE(moved.text.str().find("map x y z = 1.100"), std::string::npos);
}

TEST(PoseGraphLog, AnOptimizationLogsTheNewLoopAndTheResiduals) {
  PoseGraph graph = graphWithALoop();
  const OptimizationBaseline before = captureOptimizationBaseline(graph, 1);
  const OptimizerResult result = optimizePoseGraph(graph);
  CapturingLogger capture;
  logOptimization(capture.logger, graph, result, before);
  const std::string text = capture.text.str();
  EXPECT_NE(text.find("loop 0->1: 100.0 mm"), std::string::npos) << text;
  EXPECT_NE(text.find("pose graph residuals after:"), std::string::npos)
      << text;
}

} // namespace
