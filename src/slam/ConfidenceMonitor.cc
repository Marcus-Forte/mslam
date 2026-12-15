#include "mslam/slam/ConfidenceMonitor.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <spdlog/fmt/fmt.h>

namespace mslam {

namespace {

constexpr double kInfinity = std::numeric_limits<double>::infinity();

/// Element floor(q * n) of the sorted values (0 for none).
double orderStatistic(std::vector<double> values, double q) {
  if (values.empty()) {
    return 0.0;
  }
  const auto index = std::min(
      values.size() - 1,
      static_cast<std::size_t>(q * static_cast<double>(values.size())));
  std::nth_element(values.begin(),
                   values.begin() + static_cast<std::ptrdiff_t>(index),
                   values.end());
  return values[index];
}

std::string axisText(const Eigen::Vector3d &axis) {
  return fmt::format("[{:.2f} {:.2f} {:.2f}]", axis.x(), axis.y(), axis.z());
}

/// Fixed bins over [lo, hi) plus an underflow and an overflow bin; the value
/// of a bin is mapped back by `centre`. The quantile is that of the order
/// statistic floor(q * n), resolved to its bin; in the underflow (overflow)
/// bin the exact minimum (maximum) is returned.
template <std::size_t Bins> class Histogram {
public:
  /// @p bin_of maps a value to [0, Bins) or to -1 (below) / Bins (above).
  void add(long bin) {
    const std::size_t index = bin < 0
                                  ? 0
                                  : (bin >= static_cast<long>(Bins)
                                         ? Bins + 1
                                         : static_cast<std::size_t>(bin) + 1);
    ++counts_[index];
    ++total_;
  }

  /// The bin index (0 = underflow, Bins + 1 = overflow) of the quantile.
  std::size_t quantileBin(double q) const {
    const auto k =
        std::min(total_ - 1,
                 static_cast<std::uint64_t>(q * static_cast<double>(total_)));
    std::uint64_t cumulative = 0;
    for (std::size_t i = 0; i < counts_.size(); ++i) {
      cumulative += counts_[i];
      if (cumulative > k) {
        return i;
      }
    }
    return counts_.size() - 1;
  }

  std::uint64_t total() const { return total_; }

private:
  std::array<std::uint32_t, Bins + 2> counts_{};
  std::uint64_t total_ = 0;
};

constexpr int kLogDecades = 8; // [1e-4, 1e4]
constexpr std::size_t kLogBins = static_cast<std::size_t>(
    kLogDecades * ConfidenceMonitor::kLogBinsPerDecade);
constexpr std::size_t kPoseShareBins = 1200; // [0, 6] in 0.005

static_assert(ConfidenceMonitor::kLogMin == 1e-4 &&
              ConfidenceMonitor::kLogMax == 1e4);
static_assert(static_cast<double>(kPoseShareBins) *
                  ConfidenceMonitor::kPoseShareBin ==
              6.0);

/// A positive quantity on a log axis, with its exact minimum and maximum.
class LogStatistic {
public:
  void add(double value) {
    min_ = std::min(min_, value);
    max_ = std::max(max_, value);
    long bin = -1;
    if (std::isinf(value) || value >= ConfidenceMonitor::kLogMax) {
      bin = static_cast<long>(kLogBins);
    } else if (value >= ConfidenceMonitor::kLogMin) {
      bin = static_cast<long>(std::floor(
          (std::log10(value) - std::log10(ConfidenceMonitor::kLogMin)) *
          ConfidenceMonitor::kLogBinsPerDecade));
      bin = std::clamp(bin, 0L, static_cast<long>(kLogBins) - 1);
    }
    histogram_.add(bin);
  }

  double quantile(double q) const {
    if (histogram_.total() == 0) {
      return 0.0;
    }
    const std::size_t bin = histogram_.quantileBin(q);
    if (bin == 0) {
      return min_;
    }
    if (bin == kLogBins + 1) {
      return max_;
    }
    const double centre = std::log10(ConfidenceMonitor::kLogMin) +
                          (static_cast<double>(bin - 1) + 0.5) /
                              ConfidenceMonitor::kLogBinsPerDecade;
    return std::clamp(std::pow(10.0, centre), min_, max_);
  }
  double max() const { return histogram_.total() == 0 ? 0.0 : max_; }

private:
  Histogram<kLogBins> histogram_;
  double min_ = kInfinity;
  double max_ = -kInfinity;
};

/// A pose share on [0, 6], linear bins.
class PoseShareStatistic {
public:
  void add(double value) {
    min_ = std::min(min_, value);
    max_ = std::max(max_, value);
    const long bin = std::clamp(
        static_cast<long>(std::floor(value / ConfidenceMonitor::kPoseShareBin)),
        0L, static_cast<long>(kPoseShareBins) - 1);
    histogram_.add(bin);
  }
  double quantile(double q) const {
    if (histogram_.total() == 0) {
      return 0.0;
    }
    const std::size_t bin = histogram_.quantileBin(q);
    const double centre =
        (static_cast<double>(bin - 1) + 0.5) * ConfidenceMonitor::kPoseShareBin;
    return std::clamp(centre, min_, max_);
  }
  double min() const { return histogram_.total() == 0 ? 0.0 : min_; }
  std::uint64_t count() const { return histogram_.total(); }

private:
  Histogram<kPoseShareBins> histogram_;
  double min_ = kInfinity;
  double max_ = -kInfinity;
};

} // namespace

std::size_t ConfidenceGroupIds::idOf(std::string_view name) {
  const auto it = std::find(names_.begin(), names_.end(), name);
  if (it != names_.end()) {
    return static_cast<std::size_t>(it - names_.begin());
  }
  if (names_.size() >= kMaxConfidenceGroups) {
    return kMaxConfidenceGroups; // not followed in the statistics
  }
  names_.emplace_back(name);
  return names_.size() - 1;
}

ConfidenceSample toConfidenceSample(std::size_t scan, std::int64_t stamp_ns,
                                    const RegistrationConfidence &c,
                                    const LocalizabilityGates &gates,
                                    ConfidenceGroupIds &ids) {
  ConfidenceSample s;
  s.scan = scan;
  s.stamp_ns = stamp_ns;
  s.valid = c.valid;
  if (!c.valid) {
    s.weak = true; // no LiDAR constraints: nothing localizes the scan
    return s;
  }
  s.degenerate = c.degenerate;
  s.sigma_t_mm = 1e3 * c.sigma_translation_max;
  s.sigma_r_mrad = 1e3 * c.sigma_rotation_max;
  s.sigma0_mm = 1e3 * c.sigma0();
  s.loc_t = c.translationLocalizability();
  s.loc_r = c.rotationLocalizability();
  s.weak = s.loc_t < gates.translation || s.loc_r < gates.rotation;
  for (const ConfidenceGroup &group : c.groups) {
    const std::size_t id = ids.idOf(group.name);
    if (id < kMaxConfidenceGroups) {
      s.pose_shares[id] = group.pose_share;
      s.consistencies[id] = group.consistency;
    }
  }
  return s;
}

ConfidenceSummary summarize(std::span<const ConfidenceSample> samples,
                            std::span<const std::string> group_names,
                            const LocalizabilityGates &gates) {
  ConfidenceSummary out;
  out.scans = samples.size();
  out.gates = gates;
  std::vector<double> sigma_t, sigma_r, sigma0;
  out.loc_t_min = kInfinity;
  out.loc_r_min = kInfinity;
  for (const ConfidenceSample &s : samples) {
    out.weak_scans += s.weak ? 1U : 0U;
    if (!s.valid) {
      continue;
    }
    ++out.valid;
    out.degenerate += s.degenerate ? 1U : 0U;
    sigma_t.push_back(s.sigma_t_mm);
    sigma_r.push_back(s.sigma_r_mrad);
    sigma0.push_back(s.sigma0_mm);
    if (s.loc_t < out.loc_t_min) {
      out.loc_t_min = s.loc_t;
      out.loc_t_min_scan = s.scan;
    }
    if (s.loc_r < out.loc_r_min) {
      out.loc_r_min = s.loc_r;
      out.loc_r_min_scan = s.scan;
    }
  }
  if (out.valid == 0) {
    out.loc_t_min = out.loc_r_min = 0.0;
    return out;
  }
  out.sigma_t_median_mm = orderStatistic(sigma_t, 0.5);
  out.sigma_t_p90_mm = orderStatistic(sigma_t, 0.9);
  out.sigma_t_max_mm = *std::max_element(sigma_t.begin(), sigma_t.end());
  out.sigma_r_median_mrad = orderStatistic(sigma_r, 0.5);
  out.sigma_r_p90_mrad = orderStatistic(sigma_r, 0.9);
  out.sigma_r_max_mrad = *std::max_element(sigma_r.begin(), sigma_r.end());
  out.sigma0_median_mm = orderStatistic(sigma0, 0.5);
  const std::size_t groups = std::min(group_names.size(), kMaxConfidenceGroups);
  for (std::size_t id = 0; id < groups; ++id) {
    std::vector<double> shares, consistencies;
    for (const ConfidenceSample &s : samples) {
      if (s.valid && !std::isnan(s.pose_shares[id])) {
        shares.push_back(s.pose_shares[id]);
        consistencies.push_back(s.consistencies[id]);
      }
    }
    if (shares.empty()) {
      continue;
    }
    ConfidenceGroupStats stats;
    stats.name = group_names[id];
    stats.pose_share_min = *std::min_element(shares.begin(), shares.end());
    stats.pose_share_median = orderStatistic(std::move(shares), 0.5);
    stats.consistency_median = orderStatistic(std::move(consistencies), 0.5);
    out.groups.push_back(std::move(stats));
  }
  return out;
}

std::string formatConfidenceSummary(const ConfidenceSummary &s) {
  // The LiDAR's figures by name (zero when there is no LiDAR group).
  const ConfidenceGroupStats *lidar = s.group(kLidarGroup);
  const ConfidenceGroupStats none;
  const ConfidenceGroupStats &l = lidar != nullptr ? *lidar : none;
  std::string text = fmt::format(
      "n={} valid={} degenerate={} | sigma_t median/p90/max "
      "{:.3f}/{:.3f}/{:.3f} mm | sigma_r median/p90/max {:.3f}/{:.3f}/{:.3f} "
      "mrad | lidar share median/min {:.3f}/{:.3f} | c_L median {:.3f} | "
      "sigma0 median {:.2f} mm | loc_t min {:.4f} (scan {}) | loc_r min "
      "{:.4f} m^2 (scan {}) | weak localizability (loc_t < {:g} or loc_r < "
      "{:g}): {}",
      s.scans, s.valid, s.degenerate, s.sigma_t_median_mm, s.sigma_t_p90_mm,
      s.sigma_t_max_mm, s.sigma_r_median_mrad, s.sigma_r_p90_mrad,
      s.sigma_r_max_mrad, l.pose_share_median, l.pose_share_min,
      l.consistency_median, s.sigma0_median_mm, s.loc_t_min, s.loc_t_min_scan,
      s.loc_r_min, s.loc_r_min_scan, s.gates.translation, s.gates.rotation,
      s.weak_scans);
  if (!s.groups.empty()) {
    text += " | pose share median:";
    for (const ConfidenceGroupStats &group : s.groups) {
      text += fmt::format(" {} {:.3f}", group.name, group.pose_share_median);
    }
  }
  return text;
}

/// The run's bounded statistics (see ConfidenceMonitor.hh).
struct ConfidenceMonitor::RunStatistics {
  std::size_t scans = 0;
  std::size_t valid = 0;
  std::size_t degenerate = 0;
  std::size_t weak = 0;
  LogStatistic sigma_t, sigma_r, sigma0;
  double loc_t_min = kInfinity;
  std::size_t loc_t_min_scan = 0;
  double loc_r_min = kInfinity;
  std::size_t loc_r_min_scan = 0;
  std::array<PoseShareStatistic, kMaxConfidenceGroups> pose_share;
  std::array<LogStatistic, kMaxConfidenceGroups> consistency;

  void add(const ConfidenceSample &s) {
    ++scans;
    weak += s.weak ? 1U : 0U;
    if (!s.valid) {
      return;
    }
    ++valid;
    degenerate += s.degenerate ? 1U : 0U;
    sigma_t.add(s.sigma_t_mm);
    sigma_r.add(s.sigma_r_mrad);
    sigma0.add(s.sigma0_mm);
    if (s.loc_t < loc_t_min) {
      loc_t_min = s.loc_t;
      loc_t_min_scan = s.scan;
    }
    if (s.loc_r < loc_r_min) {
      loc_r_min = s.loc_r;
      loc_r_min_scan = s.scan;
    }
    for (std::size_t id = 0; id < kMaxConfidenceGroups; ++id) {
      if (!std::isnan(s.pose_shares[id])) {
        pose_share[id].add(s.pose_shares[id]);
        consistency[id].add(s.consistencies[id]);
      }
    }
  }
};

ConfidenceMonitor::ConfidenceMonitor(std::shared_ptr<spdlog::logger> logger,
                                     const LocalizabilityGates &gates)
    : logger_(std::move(logger)), gates_(gates),
      run_(std::make_unique<RunStatistics>()) {}

ConfidenceMonitor::~ConfidenceMonitor() = default;

ConfidenceSummary ConfidenceMonitor::summary() const {
  const RunStatistics &r = *run_;
  ConfidenceSummary out;
  out.scans = r.scans;
  out.valid = r.valid;
  out.degenerate = r.degenerate;
  out.weak_scans = r.weak;
  out.gates = gates_;
  if (r.valid == 0) {
    return out;
  }
  out.sigma_t_median_mm = r.sigma_t.quantile(0.5);
  out.sigma_t_p90_mm = r.sigma_t.quantile(0.9);
  out.sigma_t_max_mm = r.sigma_t.max();
  out.sigma_r_median_mrad = r.sigma_r.quantile(0.5);
  out.sigma_r_p90_mrad = r.sigma_r.quantile(0.9);
  out.sigma_r_max_mrad = r.sigma_r.max();
  out.sigma0_median_mm = r.sigma0.quantile(0.5);
  out.loc_t_min = r.loc_t_min;
  out.loc_t_min_scan = r.loc_t_min_scan;
  out.loc_r_min = r.loc_r_min;
  out.loc_r_min_scan = r.loc_r_min_scan;
  const auto &names = ids_.names();
  for (std::size_t id = 0; id < names.size(); ++id) {
    if (r.pose_share[id].count() == 0) {
      continue;
    }
    out.groups.push_back({names[id], r.pose_share[id].quantile(0.5),
                          r.pose_share[id].min(),
                          r.consistency[id].quantile(0.5)});
  }
  return out;
}

std::size_t ConfidenceMonitor::memoryBytes() const {
  std::size_t bytes = sizeof(*this) + sizeof(RunStatistics);
  const auto strings = [](const std::vector<std::string> &names) {
    std::size_t total = names.capacity() * sizeof(std::string);
    for (const std::string &name : names) {
      total += name.capacity() + 1;
    }
    return total;
  };
  bytes += strings(ids_.names());
  if (last_window_) {
    bytes +=
        last_window_->summary.groups.capacity() * sizeof(ConfidenceGroupStats);
    for (const auto &group : last_window_->summary.groups) {
      bytes += group.name.capacity() + 1;
    }
  }
  return bytes;
}

void ConfidenceMonitor::logIntroduction() const {
  logger_->info(
      "Confidence (per registered scan): the scan-to-map pose covariance of "
      "the registration, sigma0^2 [H^-1]_pose, reported as the largest sigma "
      "of the sensor position (mm) and rotation (mrad); relative to the map, "
      "which is taken as exact, and to the previous pose; not calibrated "
      "(optimistic: correlated point residuals). With it, per residual group "
      "(sensor), its share of the state and of the pose and its consistency, "
      "sigma0, and the LiDAR localizability (smallest translation / rotation "
      "information per point). A warning when {} of the last {} scans localize "
      "weakly (loc_t < {:g} or loc_r < {:g}). Debug: one line per scan; info: "
      "a summary every {} scans",
      kWarnWeakScans, kWarnRecentScans, gates_.translation, gates_.rotation,
      kWindowScans);
}

bool ConfidenceMonitor::add(std::size_t scan, std::int64_t stamp_ns,
                            const RegistrationConfidence &confidence) {
  const ConfidenceSample sample =
      toConfidenceSample(scan, stamp_ns, confidence, gates_, ids_);
  run_->add(sample);
  window_[added_ % kWindowScans] = sample;
  ++added_;

  if (logger_->should_log(spdlog::level::debug)) {
    if (sample.valid) {
      // Every group: share (pose share) consistency.
      std::string groups;
      for (const ConfidenceGroup &group : confidence.groups) {
        groups += fmt::format("{}{} {:.3f} (pose {:.2f}) c {:.2f}",
                              groups.empty() ? "" : ", ", group.name,
                              group.share, group.pose_share, group.consistency);
      }
      logger_->debug(
          "Confidence scan {} @ {}: sigma_t {:.3f} mm sigma_r {:.3f} mrad | "
          "{} | sigma0 {:.2f} mm | loc_t {:.4f} loc_r {:.4f} m^2{}",
          scan, stamp_ns, sample.sigma_t_mm, sample.sigma_r_mrad, groups,
          sample.sigma0_mm, sample.loc_t, sample.loc_r,
          sample.degenerate ? " | degenerate" : "");
    } else {
      logger_->debug("Confidence scan {} @ {}: none (no constraints)", scan,
                     stamp_ns);
    }
  }

  // The warning: k of the last n scans weak, edge-triggered; cleared when
  // none of the last n is.
  recent_weak_[recent_filled_ % kWarnRecentScans] = sample.weak;
  ++recent_filled_;
  const auto weak_recent = static_cast<std::size_t>(
      std::count(recent_weak_.begin(),
                 recent_weak_.begin() + static_cast<std::ptrdiff_t>(std::min(
                                            recent_filled_, kWarnRecentScans)),
                 true));
  if (!weak_warned_ && weak_recent >= kWarnWeakScans) {
    weak_warned_ = true;
    if (logger_->should_log(spdlog::level::warn)) {
      if (sample.valid) {
        logger_->warn(
            "Confidence: {} of the last {} scans localize weakly (loc_t < {:g} "
            "or loc_r < {:g}), at scan {} @ {}: loc_t {:.4f} along {}, loc_r "
            "{:.4f} m^2 about {} (weakest directions, sensor frame){}",
            weak_recent, kWarnRecentScans, gates_.translation, gates_.rotation,
            scan, stamp_ns, sample.loc_t,
            axisText(confidence.weakestTranslationAxis()), sample.loc_r,
            axisText(confidence.rotation_directions.col(0)),
            sample.degenerate ? " (degenerate)" : "");
      } else {
        logger_->warn("Confidence: {} of the last {} scans localize weakly "
                      "(loc_t < {:g} or loc_r < {:g}), at scan {} @ {}: no "
                      "constraints",
                      weak_recent, kWarnRecentScans, gates_.translation,
                      gates_.rotation, scan, stamp_ns);
      }
    }
  } else if (weak_warned_ && weak_recent == 0) {
    weak_warned_ = false;
    if (logger_->should_log(spdlog::level::info)) {
      logger_->info("Confidence: localizing well again at scan {} @ {} (none "
                    "of the last {} scans weak)",
                    scan, stamp_ns, kWarnRecentScans);
    }
  }

  if (added_ % kWindowScans != 0) {
    return false;
  }
  last_window_ = ConfidenceWindow{window_.front().scan, window_.back().scan,
                                  summarize(window_, ids_.names(), gates_)};
  if (logger_->should_log(spdlog::level::info)) {
    logger_->info("Confidence scans {}-{}: {}", last_window_->first_scan,
                  last_window_->last_scan,
                  formatConfidenceSummary(last_window_->summary));
  }
  return true;
}

} // namespace mslam
