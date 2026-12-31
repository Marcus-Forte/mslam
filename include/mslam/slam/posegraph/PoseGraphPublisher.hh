#pragma once

#include "mslam/common/Points.hh"
#include "mslam/config/Configuration.hh"
#include "mslam/slam/SlamOutput.hh"
#include "mslam/slam/posegraph/PoseGraphBackend.hh"

#include <Eigen/Geometry>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <spdlog/logger.h>
#include <vector>

namespace mslam {

/**
 * @brief The pose-graph back end together with what the output already has
 * from it: the keyframes sent, the map re-sends, and the correction
 * T_map_odom of the result applied last.
 *
 * The background is the map published before this back end started (empty
 * unless the run switched from localization to mapping): a re-send publishes it
 * first, and the output sees it as fixed keyframes at the identity, so the back
 * end's keyframe ids are offset by their number on the output side only.
 *
 * SLAM thread only.
 */
class PoseGraphPublisher {
public:
  using Clouds = std::vector<std::shared_ptr<const PointCloud>>;

  /// Makes a back end. Publishes nothing.
  /// @param output Must outlive this object.
  /// @param background The pipeline's background clouds, in the map frame. Read
  ///        at each re-send and by publishBackgroundKeyframes(); must outlive
  ///        this object.
  PoseGraphPublisher(const PoseGraphParameters &parameters,
                     std::shared_ptr<spdlog::logger> logger,
                     ISlamOutput &output, const Clouds &background);

  /// The back end, to give it scans and to seal or finish keyframes. Its
  /// results reach the output only through applyLatestResult().
  PoseGraphBackend &backend() { return backend_; }
  const PoseGraphBackend &backend() const { return backend_; }

  /// Takes the back end's latest result, if it is a new one: keeps its
  /// T_map_odom, re-sends the map when an optimization made it stale (or
  /// @p force_resend), and publishes the new keyframes, their poses and the
  /// graph status.
  /// @return true if the whole map was re-sent.
  bool applyLatestResult(bool force_resend = false);

  /// Correction of the odom frame into the map frame.
  const Eigen::Affine3d &mapFromOdom() const { return T_map_odom_; }
  /// mapFromOdom() is not the identity.
  bool corrected() const { return corrected_; }

  /// GraphStatus{PoseGraph, graph_version of the applied result}, the counts 0.
  void publishStatus();

  /// Starts a new keyframe epoch on the output (ISlamOutput::resetKeyframes())
  /// that begins with the background: one fixed keyframe per cloud, and their
  /// pose table. The back end's keyframes follow with their ids offset.
  void publishBackgroundKeyframes();
  /// Number of keyframes the output got for the background.
  std::size_t backgroundKeyframes() const { return keyframe_offset_; }

private:
  void resendMap(const PoseGraphResult &result);
  void publishKeyframes(const PoseGraphResult &result);

  /// What the output holds.
  struct Sent {
    /// The map_version of the last re-send.
    std::uint64_t map_version = 0;
    /// Keyframes whose cloud the output holds since the last re-send, and how
    /// many had been sealed then (the worker may still have been behind: their
    /// scans were wiped by the re-send and come back with later results).
    std::size_t resent_keyframes = 0;
    std::size_t resent_sealed = 0;
    /// Keyframes given to the output with addKeyframe(), and the map_version
    /// whose poses it was last given.
    std::size_t keyframes = 0;
    std::uint64_t poses_map_version = 0;
  };

  ISlamOutput &output_;
  const Clouds &background_;
  PoseGraphBackend backend_;
  std::shared_ptr<const PoseGraphResult> applied_result_;
  Eigen::Affine3d T_map_odom_ = Eigen::Affine3d::Identity();
  bool corrected_ = false;
  Sent sent_;
  std::size_t keyframe_offset_ = 0;
};

} // namespace mslam
