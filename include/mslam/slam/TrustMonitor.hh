#pragma once

#include "mslam/slam/PoseTrust.hh"
#include "mslam/slam/registration/ScanTrust.hh"

#include <bitset>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <spdlog/logger.h>
#include <string>
#include <utility>

namespace mslam {

/// The structure per constraint a scan has too little of below: the
/// localization start's `init_min_translation_information` (dimensionless) and
/// `init_min_rotation_information` (m^2), with their defaults, in every mode.
struct StructureGates {
  double translation = 0.03;
  double rotation = 0.1;
};

/**
 * @brief Turns each registered scan's ScanTrust into the published PoseTrust,
 * logs it and keeps the run's counters.
 *
 * A scan has too little structure when either information is below its gate,
 * or when nothing is left to estimate its noise from. `poorly_constrained` is
 * steady: set when kPoorScans of the last kRecentScans registered scans are
 * like that, cleared when none of them is; each change is logged once. Every
 * scan is logged at debug. It counts the scans add() is given, so a replay logs
 * the same lines as the live run of the same scans.
 *
 * Constant memory. Not thread-safe: SLAM thread only.
 */
class TrustMonitor {
public:
  static constexpr std::size_t kRecentScans = 5;
  static constexpr std::size_t kPoorScans = 3;

  explicit TrustMonitor(std::shared_ptr<spdlog::logger> logger,
                        const StructureGates &gates = {})
      : logger_(std::move(logger)), gates_(gates) {}

  /// Takes registered scan @p scan (the pipeline's number, 1 = first) at
  /// registration time @p stamp_ns.
  PoseTrust add(std::size_t scan, std::int64_t stamp_ns,
                const ScanTrust &trust);

  /// Forgets the recent scans and clears the flag; the run's counters stay.
  void reset();

  bool poorlyConstrained() const { return poorly_constrained_; }

  /// The run so far, one line: the scans, the mean (of the finite values) and
  /// maximum of each sigma, and the scans with too little structure.
  std::string summary() const;

private:
  /// Mean over the finite values, maximum over all.
  struct SigmaStatistic {
    double finite_sum = 0.0;
    std::size_t finite = 0;
    double max = 0.0;
    void add(double value);
    /// The maximum (0 or +infinity) when no value was finite.
    double mean() const;
  };

  void updateFlag(std::size_t scan, std::int64_t stamp_ns,
                  const ScanTrust &trust, bool poor);

  std::shared_ptr<spdlog::logger> logger_;
  StructureGates gates_;
  /// One bit per recent scan, the latest in bit 0.
  std::bitset<kRecentScans> recent_poor_;
  bool poorly_constrained_ = false;
  std::size_t scans_ = 0;
  std::size_t poor_scans_ = 0;
  SigmaStatistic position_;
  SigmaStatistic rotation_;
};

} // namespace mslam
