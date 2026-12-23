#pragma once

// What bench_align prints about an alignment and its --grid rows.
// localization_align.py parses `reason:`, `pose:` and the `GRID` rows: keep the
// lines, their order and the columns.

#include "mslam/map/LocalizationMap.hh"
#include "mslam/slam/ImuMath.hh"
#include "mslam/slam/Transform.hh"
#include "mslam/slam/localization/InitialAligner.hh"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <limits>
#include <numbers>
#include <numeric>
#include <optional>
#include <string>
#include <vector>

namespace mslam::bench {

inline double wrapAngle(double angle) {
  return std::remainder(angle, 2.0 * std::numbers::pi);
}

inline double degrees(double radians) {
  return radians * 180.0 / std::numbers::pi;
}

inline void printPose(const char *label, const Eigen::Affine3d &pose) {
  const SlamState state = toSlamState(pose);
  std::printf("%s %.9f %.9f %.9f %.9f %.9f %.9f", label, state.position.x(),
              state.position.y(), state.position.z(), state.rotation.x(),
              state.rotation.y(), state.rotation.z());
}

inline void printFit(const RegistrationFit &fit) {
  std::printf("matched=%zu/%zu (%.1f %%) rms=%.3f mm", fit.matched, fit.points,
              100.0 * fit.matchedFraction(), 1e3 * fit.rms_m);
}

/// `map:`, the size of the two maps and the time to build them.
inline void printMap(const LocalizationMap::Statistics &stats,
                     const LocalizationMapParameters &parameters,
                     double build_ms) {
  const auto megabytes = [](std::size_t bytes) {
    return static_cast<double>(bytes) / (1024.0 * 1024.0);
  };
  std::printf("map: read %zu, fine %zu points in %zu voxels of %g m (%d "
              "voxels radius, %.1f MB pool + %.1f MB table), coarse %zu "
              "points in %zu voxels of %g m (%d voxels radius, %.1f MB + "
              "%.1f MB), built in %.0f ms\n",
              stats.points_read, stats.points_kept, stats.voxels,
              parameters.voxel_size, parameters.search_radius,
              megabytes(stats.pool_bytes), megabytes(stats.table_bytes),
              stats.coarse_points, stats.coarse_voxels,
              parameters.coarse->voxel_size, parameters.coarse->search_radius,
              megabytes(stats.coarse_pool_bytes),
              megabytes(stats.coarse_table_bytes), build_ms);
}

/// `window:`, `imu:` and `hint:`: what the aligner was given.
inline void printInputs(unsigned num_scans, const InitialAlignment &result,
                        const InitialAlignerParameters &parameters,
                        std::size_t imu_samples, const Eigen::Vector3d &force,
                        const AlignmentHint &hint, unsigned num_threads) {
  std::printf("window: %u scans, %zu points, thinned to %zu (coarse %g m) and "
              "%zu (fine %g m)\n",
              num_scans, result.window_points, result.coarse_points,
              parameters.coarse_voxel, result.fine_points,
              parameters.fine_voxel);
  std::printf("imu: %zu samples, mean specific force %.6f %.6f %.6f (m/s^2)\n",
              imu_samples, force.x(), force.y(), force.z());
  std::printf("hint: %.3f %.3f %.3f heading %.4f rad (%.1f deg), sigma "
              "position %.3f m, heading %.4f rad (%.1f deg), threads %u\n",
              hint.pose.x, hint.pose.y, hint.pose.z, hint.pose.heading,
              degrees(hint.pose.heading), hint.position_sigma,
              hint.heading_sigma, degrees(hint.heading_sigma), num_threads);
}

/// The candidates by score: the order the coarse stage takes them in.
inline std::vector<std::size_t>
candidatesByScore(const InitialAlignment &result) {
  std::vector<std::size_t> order(result.candidates.size());
  std::iota(order.begin(), order.end(), std::size_t{0});
  std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
    return result.candidates[a].score != result.candidates[b].score
               ? result.candidates[a].score > result.candidates[b].score
               : a < b;
  });
  return order;
}

/// `candidates:`, the counts and the five best scores.
inline void printCandidates(const InitialAlignment &result,
                            const std::vector<std::size_t> &order) {
  std::printf("candidates: %zu, coarse refinements %zu, distinct results "
              "%zu; top scores (index: score of %zu coarse points, heading "
              "deg, offset m):",
              result.candidate_count, result.coarse_refinements,
              result.distinct_results, result.coarse_points);
  for (std::size_t k = 0; k < std::min<std::size_t>(5, order.size()); ++k) {
    const auto &c = result.candidates[order[k]];
    std::printf(" [%zu: %zu, %.0f, (%.1f %.1f)%s]", order[k], c.score,
                degrees(wrapAngle(c.heading)), c.offset.x(), c.offset.y(),
                c.refined ? " refined" : "");
  }
  std::printf("\n");
}

/// `reason:`, `pose:`, `fit:`, one `result N:` line each and `runner-up:`.
inline void printOutcome(const InitialAlignment &result) {
  std::printf("reason: %s\n", std::string(toString(result.reason)).c_str());
  if (result.has_pose) {
    printPose("pose:", result.pose);
    std::printf("\nfit: ");
    printFit(result.fit);
    std::printf("\n");
  } else {
    std::printf("pose: none\nfit: none\n");
  }
  for (std::size_t i = 0; i < result.results.size(); ++i) {
    const auto &entry = result.results[i];
    std::printf("result %zu: from candidate %zu, ", i, entry.candidate);
    printPose("coarse", entry.coarse_pose);
    printPose(", fine", entry.fine.pose);
    std::printf(", ");
    printFit(entry.fine.fit);
    std::printf("%s\n", entry.plausible ? "" : " (not plausible)");
  }
  if (result.runner_up) {
    printPose("runner-up:", result.runner_up->pose);
    std::printf(", ");
    printFit(result.runner_up->fit);
    std::printf(", uniqueness %.3f\n", result.uniqueness);
  } else {
    std::printf("runner-up: none, uniqueness inf\n");
  }
}

inline void printInformation(const InitialAlignment &result,
                             const InitialAlignerParameters &parameters) {
  if (!result.has_information) {
    std::printf("information: none\n");
    return;
  }
  std::printf("information: translation %.5f, rotation %.5f m^2; "
              "eigenvalues %.1f %.1f %.1f %.1f %.1f %.1f (thresholds "
              "%.4f, %.4f)\n",
              result.translation_information, result.rotation_information,
              result.eigenvalues[0], result.eigenvalues[1],
              result.eigenvalues[2], result.eigenvalues[3],
              result.eigenvalues[4], result.eigenvalues[5],
              parameters.min_translation_information,
              parameters.min_rotation_information);
}

/// `truth:`, the rank (by @p order) of the candidate nearest to @p truth and
/// the result's error against it.
inline void printTruth(const InitialAlignment &result,
                       const std::vector<std::size_t> &order,
                       const InitialPose &hint, const InitialPose &truth,
                       const InitialAlignerParameters &parameters) {
  std::size_t nearest = 0;
  double nearest_cost = std::numeric_limits<double>::infinity();
  for (std::size_t c = 0; c < result.candidates.size(); ++c) {
    const auto &candidate = result.candidates[c];
    const double dx = hint.x + candidate.offset.x() - truth.x;
    const double dy = hint.y + candidate.offset.y() - truth.y;
    const double cost = std::hypot(dx, dy) / parameters.position_step +
                        std::abs(wrapAngle(candidate.heading - truth.heading)) /
                            parameters.heading_step;
    if (cost < nearest_cost) {
      nearest_cost = cost;
      nearest = c;
    }
  }
  const auto rank = static_cast<std::size_t>(
      std::find(order.begin(), order.end(), nearest) - order.begin());
  std::printf("truth: nearest candidate %zu (score %zu) ranks %zu of %zu",
              nearest,
              result.candidates.empty() ? 0 : result.candidates[nearest].score,
              rank + 1, order.size());
  if (result.has_pose) {
    Eigen::Affine3d truth_pose = Eigen::Affine3d::Identity();
    truth_pose.rotate(
        Eigen::AngleAxisd(truth.heading, Eigen::Vector3d::UnitZ()));
    truth_pose.pretranslate(Eigen::Vector3d(truth.x, truth.y, truth.z));
    const Eigen::Vector3d dt =
        result.pose.translation() - truth_pose.translation();
    const double heading_error =
        wrapAngle(headingOf(result.pose.linear()) - truth.heading);
    std::printf("; result error %.3f mm in position, %.4f deg in heading",
                1e3 * dt.norm(), degrees(heading_error));
  }
  std::printf("\n");
}

/// `times:`, the minima over the repeats.
inline void printTimes(const AlignmentTimes &times, unsigned repeats) {
  std::printf("times: thinning %.1f ms, scoring %.1f, coarse %.1f, fine %.1f, "
              "total %.1f (minimum of %u run%s)\n",
              times.thinning_ms, times.scoring_ms, times.coarse_ms,
              times.fine_ms, times.total_ms, repeats, repeats == 1 ? "" : "s");
}

// --- The --grid CSV ----------------------------------------------------------

inline void printGridHeader() {
  std::printf("GRID,label,position_m,direction_deg,heading_deg,accepted,reason,"
              "position_error_m,rotation_error_deg,matched_fraction,matched,"
              "rms_m,uniqueness,translation_information,rotation_information,"
              "candidates,refinements,distinct,total_ms\n");
}

/// One `GRID` row; the error columns are empty without a @p reference pose.
inline void printGridRow(const std::string &label, double position,
                         double direction, double heading,
                         const InitialAlignment &result,
                         const std::optional<Eigen::Affine3d> &reference) {
  std::string position_error = "", rotation_error = "";
  if (reference && result.has_pose) {
    const Eigen::Matrix3d relative =
        reference->linear().transpose() * result.pose.linear();
    char buffer[64];
    std::snprintf(
        buffer, sizeof buffer, "%.6f",
        (result.pose.translation() - reference->translation()).norm());
    position_error = buffer;
    std::snprintf(buffer, sizeof buffer, "%.4f",
                  degrees(Eigen::AngleAxisd(relative).angle()));
    rotation_error = buffer;
  }
  std::printf(
      "GRID,%s,%g,%g,%g,%d,%s,%s,%s,%.5f,%zu,%.6f,%.4f,%.5f,"
      "%.5f,%zu,%zu,%zu,%.1f\n",
      label.c_str(), position, direction, heading, result.accepted() ? 1 : 0,
      std::string(toString(result.reason)).c_str(), position_error.c_str(),
      rotation_error.c_str(), result.fit.matchedFraction(), result.fit.matched,
      result.fit.rms_m,
      std::isinf(result.uniqueness) ? -1.0 : result.uniqueness,
      result.translation_information, result.rotation_information,
      result.candidate_count, result.coarse_refinements,
      result.distinct_results, result.times.total_ms);
  std::fflush(stdout);
}

} // namespace mslam::bench
