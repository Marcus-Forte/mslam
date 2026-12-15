#include "mslam/slam/ConfidenceMonitor.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <spdlog/fmt/fmt.h>

namespace mslam {

namespace {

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

} // namespace

ConfidenceSample toConfidenceSample(std::size_t scan, std::int64_t stamp_ns,
                                    const RegistrationConfidence &c) {
  ConfidenceSample s;
  s.scan = scan;
  s.stamp_ns = stamp_ns;
  s.valid = c.valid;
  if (!c.valid) {
    return s;
  }
  s.degenerate = c.degenerate;
  s.sigma_t_mm = 1e3 * c.sigma_translation_max;
  s.sigma_r_mrad = 1e3 * c.sigma_rotation_max;
  s.lidar_share = c.lidar().share;
  s.imu_share = c.imuShare();
  s.lidar_consistency = c.lidar().consistency;
  s.sigma0_mm = 1e3 * c.sigma0();
  s.loc_t = c.translationLocalizability();
  s.loc_r = c.rotationLocalizability();
  return s;
}

ConfidenceSummary summarize(std::span<const ConfidenceSample> samples,
                            std::span<const std::string> group_names) {
  ConfidenceSummary out;
  out.scans = samples.size();
  std::vector<double> sigma_t, sigma_r, share, consistency, sigma0;
  out.loc_t_min = std::numeric_limits<double>::infinity();
  out.loc_r_min = std::numeric_limits<double>::infinity();
  out.lidar_share_min = std::numeric_limits<double>::infinity();
  for (const ConfidenceSample &s : samples) {
    if (!s.valid) {
      continue;
    }
    ++out.valid;
    out.degenerate += s.degenerate ? 1U : 0U;
    sigma_t.push_back(s.sigma_t_mm);
    sigma_r.push_back(s.sigma_r_mrad);
    share.push_back(s.lidar_share);
    consistency.push_back(s.lidar_consistency);
    sigma0.push_back(s.sigma0_mm);
    out.lidar_share_min = std::min(out.lidar_share_min, s.lidar_share);
    out.low_lidar_share +=
        s.lidar_share < ConfidenceMonitor::kLowLidarShare ? 1U : 0U;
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
    out.loc_t_min = out.loc_r_min = out.lidar_share_min = 0.0;
    return out;
  }
  out.sigma_t_median_mm = orderStatistic(sigma_t, 0.5);
  out.sigma_t_p90_mm = orderStatistic(sigma_t, 0.9);
  out.sigma_t_max_mm = *std::max_element(sigma_t.begin(), sigma_t.end());
  out.sigma_r_median_mrad = orderStatistic(sigma_r, 0.5);
  out.sigma_r_p90_mrad = orderStatistic(sigma_r, 0.9);
  out.sigma_r_max_mrad = *std::max_element(sigma_r.begin(), sigma_r.end());
  out.lidar_share_median = orderStatistic(share, 0.5);
  out.lidar_consistency_median = orderStatistic(consistency, 0.5);
  out.sigma0_median_mm = orderStatistic(sigma0, 0.5);
  const std::size_t groups = std::min(group_names.size(), kMaxConfidenceGroups);
  for (std::size_t id = 0; id < groups; ++id) {
    std::vector<double> shares;
    for (const ConfidenceSample &s : samples) {
      if (s.valid && !std::isnan(s.pose_shares[id])) {
        shares.push_back(s.pose_shares[id]);
      }
    }
    if (!shares.empty()) {
      out.pose_share_median.push_back(
          {group_names[id], orderStatistic(std::move(shares), 0.5)});
    }
  }
  return out;
}

std::string formatConfidenceSummary(const ConfidenceSummary &s) {
  std::string text = fmt::format(
      "n={} valid={} degenerate={} | sigma_t median/p90/max "
      "{:.3f}/{:.3f}/{:.3f} mm | sigma_r median/p90/max {:.3f}/{:.3f}/{:.3f} "
      "mrad | lidar share median/min {:.3f}/{:.3f} | c_L median {:.3f} | "
      "sigma0 median {:.2f} mm | loc_t min {:.4f} (scan {}) | loc_r min "
      "{:.4f} m^2 (scan {}) | lidar share < {:.0f}: {}",
      s.scans, s.valid, s.degenerate, s.sigma_t_median_mm, s.sigma_t_p90_mm,
      s.sigma_t_max_mm, s.sigma_r_median_mrad, s.sigma_r_p90_mrad,
      s.sigma_r_max_mrad, s.lidar_share_median, s.lidar_share_min,
      s.lidar_consistency_median, s.sigma0_median_mm, s.loc_t_min,
      s.loc_t_min_scan, s.loc_r_min, s.loc_r_min_scan,
      ConfidenceMonitor::kLowLidarShare, s.low_lidar_share);
  if (!s.pose_share_median.empty()) {
    text += " | pose share median:";
    for (const auto &group : s.pose_share_median) {
      text += fmt::format(" {} {:.3f}", group.name, group.pose_share);
    }
  }
  return text;
}

std::size_t ConfidenceMonitor::groupId(const std::string &name) {
  const auto it = std::find(group_names_.begin(), group_names_.end(), name);
  if (it != group_names_.end()) {
    return static_cast<std::size_t>(it - group_names_.begin());
  }
  if (group_names_.size() >= kMaxConfidenceGroups) {
    return kMaxConfidenceGroups; // not followed in the medians
  }
  group_names_.push_back(name);
  return group_names_.size() - 1;
}

ConfidenceMonitor::ConfidenceMonitor(std::shared_ptr<spdlog::logger> logger)
    : logger_(std::move(logger)) {}

void ConfidenceMonitor::logIntroduction() const {
  logger_->info(
      "Confidence (per registered scan): the scan-to-map pose covariance of "
      "the registration, sigma0^2 [H^-1]_pose, reported as the largest sigma "
      "of the sensor position (mm) and rotation (mrad); relative to the map, "
      "which is taken as exact, and to the previous pose; not calibrated "
      "(optimistic: correlated point residuals). With it the LiDAR and IMU "
      "shares of the state (LiDAR at most 6; below {:.0f} the scan constrains "
      "the pose weakly), the LiDAR consistency c_L, sigma0 and the LiDAR "
      "localizability (smallest translation / rotation information per point). "
      "Debug: one line per scan; info: a summary every {} scans",
      kLowLidarShare, kWindowScans);
}

bool ConfidenceMonitor::add(std::size_t scan, std::int64_t stamp_ns,
                            const RegistrationConfidence &confidence) {
  ConfidenceSample sample = toConfidenceSample(scan, stamp_ns, confidence);
  if (sample.valid) {
    for (const ConfidenceGroup &group : confidence.groups) {
      const std::size_t id = groupId(group.name);
      if (id < kMaxConfidenceGroups) {
        sample.pose_shares[id] = static_cast<float>(group.pose_share);
      }
    }
  }
  samples_.push_back(sample);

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

  if (sample.valid) {
    if (!low_lidar_share_ && sample.lidar_share < kLowLidarShare) {
      low_lidar_share_ = true;
      if (logger_->should_log(spdlog::level::warn)) {
        logger_->warn(
            "Confidence: LiDAR share {:.2f} < {:.0f} at scan {} @ {}: the "
            "scan constrains the pose weakly; weakest LiDAR translation {} "
            "({:.4f} per point), rotation axis {} ({:.4f} m^2 per point), "
            "sensor frame{}",
            sample.lidar_share, kLowLidarShare, scan, stamp_ns,
            axisText(confidence.weakestTranslationAxis()), sample.loc_t,
            axisText(confidence.rotation_directions.col(0)), sample.loc_r,
            sample.degenerate ? " (degenerate)" : "");
      }
    } else if (low_lidar_share_ && sample.lidar_share >= kRecoveredLidarShare) {
      low_lidar_share_ = false;
      if (logger_->should_log(spdlog::level::info)) {
        logger_->info("Confidence: LiDAR share back at {:.2f} at scan {} @ {}",
                      sample.lidar_share, scan, stamp_ns);
      }
    }
  }

  if (samples_.size() % kWindowScans != 0) {
    return false;
  }
  const std::span<const ConfidenceSample> window(
      samples_.data() + samples_.size() - kWindowScans, kWindowScans);
  last_window_ = ConfidenceWindow{window.front().scan, window.back().scan,
                                  summarize(window, group_names_)};
  if (logger_->should_log(spdlog::level::info)) {
    logger_->info("Confidence scans {}-{}: {}", last_window_->first_scan,
                  last_window_->last_scan,
                  formatConfidenceSummary(last_window_->summary));
  }
  return true;
}

} // namespace mslam
