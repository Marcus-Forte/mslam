#include "mslam/slam/TrustMonitor.hh"

#include <algorithm>
#include <cmath>

namespace mslam {

void TrustMonitor::SigmaStatistic::add(double value) {
  if (std::isfinite(value)) {
    finite_sum += value;
    ++finite;
  }
  max = std::max(max, value);
}

double TrustMonitor::SigmaStatistic::mean() const {
  return finite > 0 ? finite_sum / static_cast<double>(finite) : max;
}

PoseTrust TrustMonitor::add(std::size_t scan, std::int64_t stamp_ns,
                            const ScanTrust &trust) {
  const bool poor = !trust.noise_estimated ||
                    trust.translation_information < gates_.translation ||
                    trust.rotation_information < gates_.rotation;
  ++scans_;
  poor_scans_ += poor ? 1U : 0U;
  position_.add(trust.position_sigma_m);
  rotation_.add(trust.rotation_sigma_rad);
  logger_->debug("Trust scan {} @ {}: position {:.3f} mm, rotation {:.3f} "
                 "mrad, structure {:.4f} / {:.4f} m^2",
                 scan, stamp_ns, 1e3 * trust.position_sigma_m,
                 1e3 * trust.rotation_sigma_rad, trust.translation_information,
                 trust.rotation_information);
  updateFlag(scan, stamp_ns, trust, poor);
  return {trust.position_sigma_m, trust.rotation_sigma_rad,
          poorly_constrained_};
}

void TrustMonitor::updateFlag(std::size_t scan, std::int64_t stamp_ns,
                              const ScanTrust &trust, bool poor) {
  recent_poor_ <<= 1;
  recent_poor_[0] = poor;
  if (!poorly_constrained_ && recent_poor_.count() >= kPoorScans) {
    poorly_constrained_ = true;
    logger_->warn(
        "Poorly constrained: {} of the last {} scans see too little structure "
        "to fix the pose in every direction (at scan {} @ {}: translation "
        "{:.4f}, gate {:g}; rotation {:.4f} m^2, gate {:g})",
        recent_poor_.count(), kRecentScans, scan, stamp_ns,
        trust.translation_information, gates_.translation,
        trust.rotation_information, gates_.rotation);
  } else if (poorly_constrained_ && recent_poor_.none()) {
    poorly_constrained_ = false;
    logger_->info("Well constrained again at scan {} @ {}", scan, stamp_ns);
  }
}

void TrustMonitor::reset() {
  recent_poor_.reset();
  poorly_constrained_ = false;
}

std::string TrustMonitor::summary() const {
  return fmt::format(
      "n={} | position sigma mean/max {:.3f}/{:.3f} mm | rotation sigma "
      "mean/max {:.3f}/{:.3f} mrad | scans with too little structure: {}",
      scans_, 1e3 * position_.mean(), 1e3 * position_.max,
      1e3 * rotation_.mean(), 1e3 * rotation_.max, poor_scans_);
}

} // namespace mslam
