#pragma once

#include "mslam/slam/ConfidenceStatus.hh"
#include "mslam/slam/registration/RegistrationConfidence.hh"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <spdlog/logger.h>
#include <string>
#include <vector>

namespace mslam {

ConfidenceSample toConfidenceSample(std::size_t scan, std::int64_t stamp_ns,
                                    const RegistrationConfidence &confidence);
/// @p group_names: the names of the group ids of ConfidenceSample::pose_shares
/// (ConfidenceMonitor::groupNames()); without them no group medians.
ConfidenceSummary summarize(std::span<const ConfidenceSample> samples,
                            std::span<const std::string> group_names = {});
/// One line, the same in mslam's log and bench_slam's `confidence:` line:
/// `n=.. valid=.. degenerate=.. | sigma_t median/p90/max ../../.. mm | ...`.
std::string formatConfidenceSummary(const ConfidenceSummary &summary);

/**
 * @brief Collects the confidence of each registered scan and logs it: one line
 * per scan at debug, a window summary at info every kWindowScans scans, a
 * warning when the LiDAR share drops below kLowLidarShare (edge-triggered, an
 * info line when it is back above kRecoveredLidarShare), and the run summary
 * (summary(), printed by its owner).
 *
 * The windows count the scans add() is given, so a replay logs the same lines
 * as the live run of the same scans. It keeps one ConfidenceSample per scan
 * (about 90 bytes) for the run's medians. Not thread-safe: SLAM thread only.
 */
class ConfidenceMonitor {
public:
  static constexpr std::size_t kWindowScans = 20;
  /// Below it the LiDAR determines less than 5 of the pose's 6 dimensions: the
  /// IMU (or nothing, on a LiDAR-only scan) carries the rest.
  static constexpr double kLowLidarShare = 5.0;
  /// The warning clears above this, so a share hovering at 5 does not flood
  /// the log.
  static constexpr double kRecoveredLidarShare = 5.25;

  explicit ConfidenceMonitor(std::shared_ptr<spdlog::logger> logger);

  /// Logs (info) what the number is; once, at startup.
  void logIntroduction() const;

  /// Takes the confidence of registered scan @p scan (invalid ones count in
  /// the windows and in `scans`, not in the statistics). Returns true when
  /// this scan completed a window of kWindowScans (lastWindow() is then that
  /// window, the one the info line logs).
  bool add(std::size_t scan, std::int64_t stamp_ns,
           const RegistrationConfidence &confidence);

  /// The last completed window; none before the first kWindowScans scans.
  const std::optional<ConfidenceWindow> &lastWindow() const {
    return last_window_;
  }

  std::span<const ConfidenceSample> samples() const { return samples_; }
  ConfidenceSummary summary() const {
    return summarize(samples_, group_names_);
  }
  /// The group names seen so far, in order of appearance (the ids of
  /// ConfidenceSample::pose_shares); at most kMaxConfidenceGroups.
  std::span<const std::string> groupNames() const { return group_names_; }

private:
  std::shared_ptr<spdlog::logger> logger_;
  std::vector<ConfidenceSample> samples_;
  /// Bounded by kMaxConfidenceGroups: one per sensor group, not per scan.
  std::vector<std::string> group_names_;
  /// The id of @p name, added if new; kMaxConfidenceGroups when the table is
  /// full.
  std::size_t groupId(const std::string &name);
  std::optional<ConfidenceWindow> last_window_;
  bool low_lidar_share_ = false;
};

} // namespace mslam
