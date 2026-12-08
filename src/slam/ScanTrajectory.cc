#include "mslam/slam/ScanTrajectory.hh"

#include <algorithm>
#include <cstddef>

namespace mslam {

std::vector<StampedPose> resolveTrajectory(std::span<const ScanRecord> records,
                                           const PoseGraphResult *result) {
  // One correction per keyframe, computed once: poses[k] * poses_odom[k]^-1.
  std::vector<Eigen::Affine3d> corrections;
  if (result != nullptr) {
    const std::size_t count =
        std::min(result->poses.size(), result->poses_odom.size());
    corrections.reserve(count);
    for (std::size_t k = 0; k < count; ++k) {
      corrections.emplace_back(result->poses[k] *
                               inverseRigid(result->poses_odom[k]));
    }
  }

  std::vector<StampedPose> out;
  out.reserve(records.size());
  for (const ScanRecord &record : records) {
    StampedPose row;
    row.stamp_ns = record.stamp_ns;
    if (result == nullptr || record.keyframe_id < 0) {
      row.pose = record.T_odom_scan;
    } else if (const auto k = static_cast<std::size_t>(record.keyframe_id);
               k < corrections.size()) {
      row.pose = corrections[k] * record.T_odom_scan;
    } else {
      row.pose = result->T_map_odom * record.T_odom_scan;
    }
    out.push_back(row);
  }
  return out;
}

} // namespace mslam
