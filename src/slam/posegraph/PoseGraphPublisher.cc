#include "mslam/slam/posegraph/PoseGraphPublisher.hh"

#include "mslam/slam/Transform.hh"

#include <algorithm>
#include <utility>

namespace mslam {

PoseGraphPublisher::PoseGraphPublisher(const PoseGraphParameters &parameters,
                                       std::shared_ptr<spdlog::logger> logger,
                                       ISlamOutput &output,
                                       const Clouds &background)
    : output_(output), background_(background),
      backend_(parameters, std::move(logger)) {
  startOver();
}

void PoseGraphPublisher::startOver() {
  applied_result_ = backend_.latestResult();
  T_map_odom_ = Eigen::Affine3d::Identity();
  corrected_ = false;
  sent_ = {};
  sent_.map_version = applied_result_->map_version;
  sent_.poses_map_version = applied_result_->map_version;
  keyframe_offset_ = 0;
  origin_seal_countdown_ = 0;
}

void PoseGraphPublisher::reset() {
  backend_.reset();
  startOver();
  publishStatus();
}

bool PoseGraphPublisher::applyLatestResult(bool force_resend) {
  auto result = backend_.latestResult();
  if (result == applied_result_ && !force_resend) {
    return false;
  }
  applied_result_ = result;
  T_map_odom_ = result->T_map_odom;
  corrected_ = !T_map_odom_.matrix().isIdentity(0.0);

  const bool resend = force_resend || result->map_version != sent_.map_version;
  if (resend) {
    resendMap(*result);
  } else if (sent_.resent_keyframes < sent_.resent_sealed &&
             result->map_clouds.size() > sent_.resent_keyframes) {
    // The worker was behind at the last re-send: those keyframes' scans were
    // wiped with the old map, so give their clouds now.
    const std::size_t end =
        std::min(result->map_clouds.size(), sent_.resent_sealed);
    for (; sent_.resent_keyframes < end; ++sent_.resent_keyframes) {
      output_.updateMapIncrement(result->map_clouds[sent_.resent_keyframes]);
    }
  }

  publishKeyframes(*result);

  GraphStatus status;
  status.strategy = SlamStrategy::PoseGraph;
  status.graph_version = result->graph_version;
  status.keyframes = result->stats.keyframes;
  status.loop_closures = result->stats.loop_edges;
  output_.updateGraphStatus(status);
  return resend;
}

void PoseGraphPublisher::publishKeyframes(const PoseGraphResult &result) {
  // Keyframe-aware outputs: each new keyframe once (its mini map in its own
  // frame), then only poses when an optimization moved them.
  // The output's ids start with the background keyframes (keyframe_offset_ of
  // them, at the identity); the back end's own ids, the records and
  // GraphStatus::keyframes stay un-offset.
  for (; sent_.keyframes < result.poses.size(); ++sent_.keyframes) {
    output_.addKeyframe(keyframe_offset_ + sent_.keyframes,
                        result.poses[sent_.keyframes],
                        result.mini_maps[sent_.keyframes]);
  }
  if (result.map_version == sent_.poses_map_version) {
    return;
  }
  sent_.poses_map_version = result.map_version;
  if (keyframe_offset_ == 0) {
    output_.updateKeyframePoses(result.graph_version, result.poses);
    return;
  }
  std::vector<Eigen::Affine3d> table(keyframe_offset_,
                                     Eigen::Affine3d::Identity());
  table.insert(table.end(), result.poses.begin(), result.poses.end());
  output_.updateKeyframePoses(result.graph_version, table);
}

void PoseGraphPublisher::resendMap(const PoseGraphResult &result) {
  sent_.map_version = result.map_version;
  output_.clearMap(); // keyframes stay valid: only the point map is re-sent
  // The background first: the clear wiped it from the viewers' map too, and it
  // is not part of the graph.
  for (const auto &cloud : background_) {
    output_.updateMapIncrement(cloud);
  }
  for (const auto &cloud : result.map_clouds) {
    if (cloud && !cloud->empty()) {
      output_.updateMapIncrement(cloud);
    }
  }
  sent_.resent_keyframes = result.map_clouds.size();
  sent_.resent_sealed = backend_.sealedKeyframes();
  if (backend_.hasOpenKeyframe()) {
    PointCloud open = backend_.openMiniMap();
    transformCloud(
        Eigen::Affine3d(T_map_odom_ * backend_.openKeyframePoseOdom()), open);
    if (!open.empty()) {
      output_.updateMapIncrement(std::move(open));
    }
  }
}

void PoseGraphPublisher::publishStatus() {
  GraphStatus status;
  status.strategy = SlamStrategy::PoseGraph;
  status.graph_version = applied_result_->graph_version;
  output_.updateGraphStatus(status);
}

void PoseGraphPublisher::publishBackgroundKeyframes() {
  output_.resetKeyframes();
  keyframe_offset_ = background_.size();
  for (std::size_t i = 0; i < background_.size(); ++i) {
    output_.addKeyframe(i, Eigen::Affine3d::Identity(), background_[i]);
  }
  if (keyframe_offset_ > 0) {
    const std::vector<Eigen::Affine3d> table(keyframe_offset_,
                                             Eigen::Affine3d::Identity());
    output_.updateKeyframePoses(applied_result_->graph_version, table);
  }
}

void PoseGraphPublisher::sealOriginIfDue() {
  // The viewers draw only sealed keyframes, so without this the map of a still
  // sensor would not be published.
  if (origin_seal_countdown_ > 0 && --origin_seal_countdown_ == 0 &&
      backend_.sealedKeyframes() == 0) {
    backend_.sealOpenKeyframe(CloseReason::Seed);
  }
}

} // namespace mslam
