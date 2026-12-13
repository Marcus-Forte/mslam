#pragma once

#include "mslam/config/IConfig.hh"
#include "mslam/slam/posegraph/PoseGraphBackend.hh"

#include <Eigen/Geometry>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace mslam {

/// What SlamPipeline remembers of one scan that reached the back-end step: the
/// odom-frame pose the estimator gave it and the keyframe it went into. The
/// map-frame pose is not known until the end (a later loop closure moves the
/// keyframes), see resolveTrajectory().
struct ScanRecord {
  /// Registration time: the scan's last point (`t_end`), or the first point's
  /// time when the scan has no per-point timing.
  std::int64_t stamp_ns = 0;
  /// Pose of the scan in the odom frame, the transform given to the back end.
  Eigen::Affine3d T_odom_scan = Eigen::Affine3d::Identity();
  /// The keyframe the scan went into (its index in PoseGraphResult::poses once
  /// that keyframe is in the graph); -1 for the odometry strategy.
  std::int64_t keyframe_id = -1;
  /// One of the first SlamPipeline::kInitScans scans: inserted at the identity
  /// pose, not registered and not deskewed.
  bool seed = false;
};

/// One stretch of a run in one mode (SlamPipeline::modeSegments(); the TUM
/// header's `# modes =` line).
struct ModeSegment {
  SlamMode mode = SlamMode::Mapping;
  /// The registration time of the first scan processed in it; none until that
  /// scan comes (and for a segment that never got one).
  std::optional<std::int64_t> start_ns;
};

/// A pose at a time.
struct StampedPose {
  std::int64_t stamp_ns = 0;
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
};

/// The map-frame pose of every record, in record order, with its stamp.
///
/// With the pose-graph @p result, a record whose keyframe k is in the result
/// gets `(poses[k] * inverseRigid(poses_odom[k])) * T_odom_scan`: the
/// keyframe's correction applied to the scan, the model of the published map.
/// It is the grouping of `PoseGraphBackend` and of `bench_slam`'s map pose, so
/// the last scan resolves to `SlamPipeline::mapFromOdom() * T_odom` bit for bit
/// once an optimization has run. A keyframe that is not in the result yet (the
/// open one, or one still queued for the worker) gets `result->T_map_odom *
/// T_odom_scan`. With the odometry strategy (no keyframe ids) or a null @p
/// result the odom pose is returned unchanged.
std::vector<StampedPose> resolveTrajectory(std::span<const ScanRecord> records,
                                           const PoseGraphResult *result);

} // namespace mslam
