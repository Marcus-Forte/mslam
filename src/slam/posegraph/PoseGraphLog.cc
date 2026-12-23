#include "mslam/slam/posegraph/PoseGraphLog.hh"

#include "mslam/slam/Transform.hh"

#include <spdlog/fmt/fmt.h>
#include <string>

namespace mslam {

void logKeyframe(spdlog::logger &logger, const PoseGraph &graph,
                 const SealedKeyframe &sealed, bool map_moved,
                 std::size_t owned_points) {
  const Keyframe &keyframe = graph.keyframes.back();
  const Eigen::Matrix3d rotation = keyframe.pose_odom.linear();
  const Eigen::Vector3d position = keyframe.pose_odom.translation();
  const Eigen::Vector3d rpy = rotationToEuler(rotation) * (180.0 / M_PI);

  std::string map = "map = odom";
  if (map_moved) {
    const Eigen::Matrix3d map_rotation = keyframe.pose.linear();
    const Eigen::Vector3d map_position = keyframe.pose.translation();
    const Eigen::Vector3d map_rpy =
        rotationToEuler(map_rotation) * (180.0 / M_PI);
    map = fmt::format("map x y z = {:.3f} {:.3f} {:.3f} m, rpy = {:.2f} "
                      "{:.2f} {:.2f} deg",
                      map_position.x(), map_position.y(), map_position.z(),
                      map_rpy.x(), map_rpy.y(), map_rpy.z());
  }

  std::string from_previous;
  if (graph.keyframes.size() > 1) {
    const PoseEdge &odometry = graph.edges.back();
    const Eigen::Matrix3d step = odometry.measured.linear();
    const Eigen::Vector3d moved = odometry.measured.translation();
    from_previous = fmt::format(
        " | from kf {}: {:.2f} m {:.2f} deg", odometry.from, moved.norm(),
        Eigen::AngleAxisd(step).angle() * (180.0 / M_PI));
  }

  logger.info(
      "keyframe {}/{} @ {:.2f} s ({} scans, {:.2f} s, closed by {}) | odom x y "
      "z = {:.3f} {:.3f} {:.3f} m, rpy = {:.2f} {:.2f} {:.2f} deg, {}{} | "
      "owned {} pts (total {}), view {} pts",
      keyframe.id, graph.keyframes.size(),
      1e-9 * static_cast<double>(keyframe.stamp_ns -
                                 graph.keyframes.front().stamp_ns),
      keyframe.scan_count,
      1e-9 * static_cast<double>(sealed.last_stamp_ns - keyframe.stamp_ns),
      toString(sealed.close_reason), position.x(), position.y(), position.z(),
      rpy.x(), rpy.y(), rpy.z(), map, from_previous,
      keyframe.mini_map ? keyframe.mini_map->size() : 0, owned_points,
      keyframe.view ? keyframe.view->size() : 0);
}

OptimizationBaseline captureOptimizationBaseline(const PoseGraph &graph,
                                                 std::size_t first_new_loop) {
  OptimizationBaseline before;
  before.first_new_loop = first_new_loop;
  for (std::size_t e = first_new_loop; e < graph.edges.size(); ++e) {
    before.loop_before.push_back(edgeResidualNorms(graph, graph.edges[e]));
  }
  for (const auto &kf : graph.keyframes) {
    before.poses_before.push_back(kf.pose);
  }
  before.map_odom_before = mapOdomCorrection(graph.keyframes.back());
  return before;
}

void logOptimization(spdlog::logger &logger, const PoseGraph &graph,
                     const OptimizerResult &result,
                     const OptimizationBaseline &before) {
  const std::size_t edges = graph.edges.size();

  // Line 1: the cost, and the new loop edge(s) before and after.
  std::string loops;
  for (std::size_t e = before.first_new_loop; e < edges; ++e) {
    const PoseEdge &edge = graph.edges[e];
    const EdgeResidual was = before.loop_before[e - before.first_new_loop];
    const EdgeResidual after = edgeResidualNorms(graph, edge);
    loops += fmt::format(
        " | loop {}->{}: {:.1f} mm {:.2f} mrad -> {:.2f} mm {:.3f} mrad "
        "(verify rms {:.1f} mm, matched {:.0f} %)",
        edge.from, edge.to, 1e3 * was.translation_m, 1e3 * was.rotation_rad,
        1e3 * after.translation_m, 1e3 * after.rotation_rad,
        1e3 * edge.verify_rms, 100.0 * edge.verify_matched_fraction);
  }
  logger.info("pose graph: {} keyframes, {} edges, {} in {} iterations, cost "
              "{:.4g} -> {:.4g}, chi2/dof {:.3g} -> {:.3g}{}",
              graph.keyframes.size(), edges,
              result.converged ? "converged" : "NOT converged",
              result.iterations, result.initial_cost, result.final_cost,
              normalizedChiSquared(result.initial_cost, edges),
              normalizedChiSquared(result.final_cost, edges), loops);

  // Line 2: every edge after the optimization, and what it moved.
  const GraphErrorStats errors = graphErrorStats(graph);
  std::string worst = "none";
  if (errors.worst_edge != GraphErrorStats::kNoEdge) {
    const PoseEdge &edge = graph.edges[errors.worst_edge];
    worst = fmt::format("{}->{} {} ({:.1f} sigma)", edge.from, edge.to,
                        edge.kind == EdgeKind::Loop ? "loop" : "odometry",
                        errors.worst_sigmas);
  }
  const LargestPoseChange moved = largestPoseChange(before.poses_before, graph);
  const PoseDelta map_odom = poseDelta(
      before.map_odom_before, mapOdomCorrection(graph.keyframes.back()));
  const auto group = [](const EdgeGroupStats &g) {
    return fmt::format("max/rms {:.1f}/{:.1f} mm {:.2f}/{:.2f} mrad (n={})",
                       1e3 * g.max_translation_m, 1e3 * g.rms_translation_m,
                       1e3 * g.max_rotation_rad, 1e3 * g.rms_rotation_rad,
                       g.count);
  };
  logger.info("pose graph residuals after: odometry {} | loops {} | worst {} | "
              "moved: keyframe {} by {:.1f} mm, keyframe {} by {:.2f} mrad, "
              "T_map_odom by {:.1f} mm {:.2f} mrad",
              group(errors.odometry), group(errors.loop), worst,
              moved.translation_keyframe, 1e3 * moved.max.translation_m,
              moved.rotation_keyframe, 1e3 * moved.max.rotation_rad,
              1e3 * map_odom.translation_m, 1e3 * map_odom.rotation_rad);
}

} // namespace mslam
