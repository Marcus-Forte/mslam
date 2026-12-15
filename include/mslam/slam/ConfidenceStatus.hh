#pragma once

#include "mslam/slam/registration/RegistrationConfidence.hh"

#include <Eigen/Dense>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace mslam {

/// The most groups the statistics follow (the first that appear; a
/// registration has a handful). More are still published per scan, logged per
/// scan and shown, just not in the window and run statistics.
inline constexpr std::size_t kMaxConfidenceGroups = 8;

/// The LiDAR localizability gates a scan is weak below: the localization
/// start's `init_min_translation_information` (dimensionless, per point) and
/// `init_min_rotation_information` (m^2 per point), with their defaults. The
/// confidence warning and the window's weak count use them in every mode.
struct LocalizabilityGates {
  double translation = 0.03;
  double rotation = 0.1;
};

/// Group ids for the statistics: the index of a name in the order the names
/// first appeared, at most kMaxConfidenceGroups names (one per sensor group,
/// never per scan).
class ConfidenceGroupIds {
public:
  /// The id of @p name, added if new; kMaxConfidenceGroups when the table is
  /// full and @p name is not in it.
  std::size_t idOf(std::string_view name);
  const std::vector<std::string> &names() const { return names_; }

private:
  std::vector<std::string> names_;
};

/// The per-scan figures of a RegistrationConfidence the statistics use, in the
/// units they print (200 bytes).
struct ConfidenceSample {
  std::size_t scan = 0;      ///< the pipeline's scan number (1 = first)
  std::int64_t stamp_ns = 0; ///< registration time (the scan's last point)
  bool valid = false;
  bool degenerate = false;
  /// Below either localizability gate, or invalid (no LiDAR constraints, so
  /// nothing localizes the scan).
  bool weak = false;
  double sigma_t_mm = 0.0;   ///< largest sensor position sigma
  double sigma_r_mrad = 0.0; ///< largest sensor rotation sigma
  double sigma0_mm = 0.0;
  double loc_t = 0.0; ///< smallest translation information / m_L
  double loc_r = 0.0; ///< smallest rotation information / m_L, m^2
  /// Per group, by ConfidenceGroupIds id: the pose share and the consistency;
  /// NaN for a group this scan did not have.
  std::array<double, kMaxConfidenceGroups> pose_shares = nans();
  std::array<double, kMaxConfidenceGroups> consistencies = nans();

private:
  static std::array<double, kMaxConfidenceGroups> nans() {
    std::array<double, kMaxConfidenceGroups> nan{};
    nan.fill(std::numeric_limits<double>::quiet_NaN());
    return nan;
  }
};

/// One group's statistics over a window or a run (the valid scans that had
/// the group).
struct ConfidenceGroupStats {
  std::string name;
  double pose_share_median = 0.0;
  double pose_share_min = 0.0;
  double consistency_median = 0.0;
};

/// Window or run statistics over registered scans: over the valid ones, the
/// counts over all. Exact order statistics (the element at floor(q * n) of the
/// sorted values) for a window and for summarize(); ConfidenceMonitor's run
/// summary has its medians and p90 at histogram resolution
/// (ConfidenceMonitor.hh) and the rest exact.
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
  double sigma0_median_mm = 0.0;
  double loc_t_min = 0.0;
  std::size_t loc_t_min_scan = 0;
  double loc_r_min = 0.0;
  std::size_t loc_r_min_scan = 0;
  /// Scans below either localizability gate, invalid ones included.
  std::size_t weak_scans = 0;
  /// The gates `weak_scans` was counted with.
  LocalizabilityGates gates;
  /// Per group, in the order the groups first appeared.
  std::vector<ConfidenceGroupStats> groups;

  /// The group called @p name, or nullptr.
  const ConfidenceGroupStats *group(std::string_view name) const {
    for (const ConfidenceGroupStats &g : groups) {
      if (g.name == name) {
        return &g;
      }
    }
    return nullptr;
  }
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
  /// frame for odometry, the loaded map's frame in localization, the map frame
  /// with the pose graph once it corrected (transformPoseCovariance() with
  /// T_map_odom).
  Eigen::Matrix<double, 6, 6> published_pose_covariance =
      Eigen::Matrix<double, 6, 6>::Zero();
};

/// What ISlamOutput::updateConfidence() carries: both parts absent until the
/// first registered scan (the window until the first completed window), and
/// absent again after a reset. Holds a few groups (vectors of strings), so a
/// copy allocates: SlamServer keeps it as an immutable shared snapshot.
struct ConfidenceStatus {
  std::optional<ScanConfidenceStatus> scan;
  std::optional<ConfidenceWindow> window;
};

/// The sample of one scan's confidence (@p ids gives the group ids, adding new
/// names; @p gates decide `weak`).
ConfidenceSample toConfidenceSample(std::size_t scan, std::int64_t stamp_ns,
                                    const RegistrationConfidence &confidence,
                                    const LocalizabilityGates &gates,
                                    ConfidenceGroupIds &ids);

} // namespace mslam
