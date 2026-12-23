#pragma once

#include "mslam/slam/posegraph/KeyframeBuilder.hh"
#include "mslam/slam/posegraph/PoseGraph.hh"
#include "mslam/slam/posegraph/PoseGraphOptimizer.hh"

#include <cstddef>
#include <spdlog/logger.h>
#include <vector>

namespace mslam {

// The info lines of the pose-graph back end. They only read the graph.

/// The line of the keyframe that just entered @p graph (its last one, with its
/// odometry edge, the last edge, unless it is the first).
/// @param sealed What the keyframe was made from: when and why it closed.
/// @param map_moved Whether an optimization has moved T_map_odom away from the
///        identity: only then does the map pose differ from the odom pose and
///        get printed.
/// @param owned_points Points owned by all keyframes, this one included.
void logKeyframe(spdlog::logger &logger, const PoseGraph &graph,
                 const SealedKeyframe &sealed, bool map_moved,
                 std::size_t owned_points);

/// What the lines of an optimization compare against, read before the
/// optimizer moves anything.
struct OptimizationBaseline {
  std::size_t first_new_loop = 0;        ///< index into PoseGraph::edges
  std::vector<EdgeResidual> loop_before; ///< of the edges from there on
  std::vector<Eigen::Affine3d> poses_before;
  Eigen::Affine3d map_odom_before = Eigen::Affine3d::Identity();
};

/// The baseline of @p graph (not empty), whose edges from @p first_new_loop on
/// are the loop edges about to be optimized for the first time.
OptimizationBaseline captureOptimizationBaseline(const PoseGraph &graph,
                                                 std::size_t first_new_loop);

/// The two lines of an optimization: cost and the new loop edges before and
/// after, then all edges after and how far the optimization moved the poses.
void logOptimization(spdlog::logger &logger, const PoseGraph &graph,
                     const OptimizerResult &result,
                     const OptimizationBaseline &before);

} // namespace mslam
