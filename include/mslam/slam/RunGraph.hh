#pragma once

#include "mslam/common/Points.hh"
#include "mslam/slam/posegraph/PoseGraphBackend.hh"

#include "msensor/interface/ICamera.hh"

#include <Eigen/Geometry>
#include <cstdint>
#include <memory>
#include <vector>

namespace mslam {

/// One keyframe of a run.
struct RunKeyframe {
  std::int64_t stamp_ns = 0; ///< its opening scan's registration time
  Eigen::Affine3d pose = Eigen::Affine3d::Identity(); ///< map frame
  /// Everything it saw, thinned, in its own frame.
  std::shared_ptr<const PointCloud> view;
  std::shared_ptr<const msensor::CameraFrame> image; ///< null: none
};

/// The keyframes of a whole run, over its mapping segments. A keyframe's index
/// is its id. No edge joins two segments.
struct RunGraph {
  std::vector<RunKeyframe> keyframes;
  std::vector<PoseEdge> edges;
};

/// Appends the keyframes of @p result, after those there are, and its edges
/// with their ids offset to match.
void appendGraph(RunGraph &graph, const PoseGraphResult &result);

} // namespace mslam
