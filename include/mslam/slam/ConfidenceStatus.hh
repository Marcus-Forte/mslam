#pragma once

#include "mslam/slam/registration/RegistrationConfidence.hh"

#include <Eigen/Dense>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace mslam {

/// The most groups the run statistics follow (the first that appear; a
/// registration has a handful). More are still published, logged per scan and
/// shown, just not in the medians.
inline constexpr std::size_t kMaxConfidenceGroups = 8;

/// The per-scan figures of a RegistrationConfidence the monitor keeps, in the
/// units it prints.
struct ConfidenceSample {
  std::size_t scan = 0;      ///< the pipeline's scan number (1 = first)
  std::int64_t stamp_ns = 0; ///< registration time (the scan's last point)
  bool valid = false;
  bool degenerate = false;
  double sigma_t_mm = 0.0;   ///< largest sensor position sigma
  double sigma_r_mrad = 0.0; ///< largest sensor rotation sigma
  double lidar_share = 0.0;
  double imu_share = 0.0;
  double lidar_consistency = 0.0;
  double sigma0_mm = 0.0;
  double loc_t = 0.0; ///< smallest translation information / m_L
  double loc_r = 0.0; ///< smallest rotation information / m_L, m^2
  /// The pose share of each group, by the monitor's group id (the index of its
  /// name in ConfidenceMonitor::groupNames(); the first kMaxConfidenceGroups
  /// names only), NaN for a group this scan did not have.
  std::array<float, kMaxConfidenceGroups> pose_shares = [] {
    std::array<float, kMaxConfidenceGroups> nan{};
    nan.fill(std::numeric_limits<float>::quiet_NaN());
    return nan;
  }();
};

/// Run-wide or window statistics over ConfidenceSamples (the valid ones; the
/// counts cover all). Medians and percentiles are order statistics (the
/// element at floor(q * n) of the sorted values).
struct ConfidenceSummary {
  std::size_t scans = 0;
  std::size_t valid = 0;
  std::size_t degenerate = 0;
  double sigma_t_median_mm = 0.0;
  double sigma_t_p90_mm = 0.0;
  double sigma_t_max_mm = 0.0;
  double sigma_r_median_mrad = 0.0;
  double sigma_r_p90_mrad = 0.0;
  double sigma_r_max_mrad = 0.0;
  double lidar_share_median = 0.0;
  double lidar_share_min = 0.0;
  double lidar_consistency_median = 0.0;
  double sigma0_median_mm = 0.0;
  double loc_t_min = 0.0;
  std::size_t loc_t_min_scan = 0;
  double loc_r_min = 0.0;
  std::size_t loc_r_min_scan = 0;
  /// Valid scans whose LiDAR share is below ConfidenceMonitor::kLowLidarShare.
  std::size_t low_lidar_share = 0;
  /// The median pose share of each group over the valid scans that had it, in
  /// the order the groups first appeared.
  struct GroupMedian {
    std::string name;
    double pose_share = 0.0;
  };
  std::vector<GroupMedian> pose_share_median;
};

/// A completed window of ConfidenceMonitor::kWindowScans registered scans: the
/// pipeline scan numbers of its first and last scan and its summary (what the
/// monitor's info line logs).
struct ConfidenceWindow {
  std::size_t first_scan = 0;
  std::size_t last_scan = 0;
  ConfidenceSummary summary;
};

/// The latest registered scan's confidence, as the output publishes it.
struct ScanConfidenceStatus {
  std::size_t scan = 0;      ///< the pipeline's scan number (1 = first)
  std::int64_t stamp_ns = 0; ///< registration time (the scan's last point)
  RegistrationConfidence confidence;
  /// confidence.pose_covariance in the frame of the published pose: the odom
  /// frame for odometry and localization, the map frame with the pose graph
  /// once it corrected (transformPoseCovariance() with T_map_odom).
  Eigen::Matrix<double, 6, 6> published_pose_covariance =
      Eigen::Matrix<double, 6, 6>::Zero();
};

/// What ISlamOutput::updateConfidence() carries: both parts absent until the
/// first registered scan (the window until the first completed window), and
/// absent again after a reset.
struct ConfidenceStatus {
  std::optional<ScanConfidenceStatus> scan;
  std::optional<ConfidenceWindow> window;
};

} // namespace mslam
