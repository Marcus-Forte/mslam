#pragma once

#include "mslam/slam/ConfidenceStatus.hh"
#include "mslam/slam/registration/RegistrationConfidence.hh"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <spdlog/logger.h>
#include <string>
#include <vector>

namespace mslam {

/// Exact statistics over @p samples (order statistics: the element at
/// floor(q * n) of the sorted values); @p group_names are the names of the
/// samples' group ids (ConfidenceGroupIds::names()), @p gates the gates their
/// `weak` flags were set with. What a window and bench_slam's `confidence:`
/// line use.
ConfidenceSummary summarize(std::span<const ConfidenceSample> samples,
                            std::span<const std::string> group_names,
                            const LocalizabilityGates &gates);
/// One line, the same in mslam's log and bench_slam's `confidence:` line:
/// `n=.. valid=.. degenerate=.. | sigma_t median/p90/max ../../.. mm | ...`.
/// The LiDAR figures are read from the group named kLidarGroup.
std::string formatConfidenceSummary(const ConfidenceSummary &summary);

/**
 * @brief Collects the confidence of each registered scan and logs it: one line
 * per scan at debug, a window summary at info every kWindowScans scans, a
 * warning when the scans localize weakly (below), and the run summary
 * (summary(), printed by its owner).
 *
 * The warning is keyed on the LiDAR localizability, which is absolute and per
 * point (the LiDAR share is relative: it falls whenever another group gains
 * weight, so it is logged for information only). It fires, edge-triggered,
 * when at least kWarnWeakScans of the last kWarnRecentScans registered scans
 * are weak (below either LocalizabilityGates gate, or invalid), naming the
 * weakest direction; an info line says when none of the last
 * kWarnRecentScans is weak any more.
 *
 * Memory does not depend on the run's length: a ring of kWindowScans samples
 * for the windows and fixed run statistics, allocated at construction.
 * - Exact: the counts, the maxima of the sigmas, the minima of the
 *   localizability (with their scans) and of each group's pose share.
 * - Histograms, for the run's medians and 90th percentiles: the sigmas, sigma0
 *   and each group's consistency in kLogBinsPerDecade bins per decade over
 *   [kLogMin, kLogMax] (a reported value is the bin's geometric centre, within
 *   a factor 10^(0.5 / kLogBinsPerDecade) ~ 1.023 of the exact order
 *   statistic; outside the range, the exact minimum or maximum), and each
 *   group's pose share in bins of kPoseShareBin over [0, 6] (within
 *   kPoseShareBin / 2).
 * - At most kMaxConfidenceGroups groups.
 * bench_slam keeps every sample through its output and prints exact figures
 * with summarize().
 *
 * The windows count the scans add() is given, so a replay logs the same lines
 * as the live run of the same scans. Not thread-safe: SLAM thread only.
 */
class ConfidenceMonitor {
public:
  static constexpr std::size_t kWindowScans = 20;
  static constexpr std::size_t kWarnRecentScans = 5;
  static constexpr std::size_t kWarnWeakScans = 3;
  static constexpr int kLogBinsPerDecade = 50;
  static constexpr double kLogMin = 1e-4;
  static constexpr double kLogMax = 1e4;
  static constexpr double kPoseShareBin = 0.005;

  explicit ConfidenceMonitor(std::shared_ptr<spdlog::logger> logger,
                             const LocalizabilityGates &gates = {});
  ~ConfidenceMonitor();
  ConfidenceMonitor(const ConfidenceMonitor &) = delete;
  ConfidenceMonitor &operator=(const ConfidenceMonitor &) = delete;

  /// Logs (info) what the number is; once, at startup.
  void logIntroduction() const;

  /// Takes the confidence of registered scan @p scan (invalid ones count in
  /// the windows and in `scans`, and as weak, not in the other statistics).
  /// Returns true when this scan completed a window of kWindowScans
  /// (lastWindow() is then that window, the one the info line logs).
  bool add(std::size_t scan, std::int64_t stamp_ns,
           const RegistrationConfidence &confidence);

  /// The last completed window; none before the first kWindowScans scans.
  const std::optional<ConfidenceWindow> &lastWindow() const {
    return last_window_;
  }

  /// The run so far (histogram medians, see above).
  ConfidenceSummary summary() const;

  const LocalizabilityGates &gates() const { return gates_; }
  /// The group names seen so far, in order of appearance; at most
  /// kMaxConfidenceGroups.
  std::span<const std::string> groupNames() const { return ids_.names(); }

  /// The bytes the monitor holds: the object, its run statistics and the
  /// heap blocks of its names and last window. Constant once the groups and
  /// the first window are known (tests).
  std::size_t memoryBytes() const;

private:
  struct RunStatistics;

  std::shared_ptr<spdlog::logger> logger_;
  LocalizabilityGates gates_;
  ConfidenceGroupIds ids_;
  std::unique_ptr<RunStatistics> run_;
  std::array<ConfidenceSample, kWindowScans> window_;
  std::size_t added_ = 0; ///< scans add() was given
  std::optional<ConfidenceWindow> last_window_;
  /// Weak flags of the last kWarnRecentScans scans (ring).
  std::array<bool, kWarnRecentScans> recent_weak_{};
  std::size_t recent_filled_ = 0;
  bool weak_warned_ = false;
};

} // namespace mslam
