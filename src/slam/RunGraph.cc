#include "mslam/slam/RunGraph.hh"

#include <cstddef>

namespace mslam {

void appendGraph(RunGraph &graph, const PoseGraphResult &result) {
  const std::size_t offset = graph.keyframes.size();
  for (std::size_t k = 0; k < result.poses.size(); ++k) {
    graph.keyframes.push_back({.stamp_ns = result.stamps_ns[k],
                               .pose = result.poses[k],
                               .view = result.views[k],
                               .image = nullptr});
  }
  for (PoseEdge edge : result.edges) {
    edge.from += offset;
    edge.to += offset;
    graph.edges.push_back(edge);
  }
}

} // namespace mslam
