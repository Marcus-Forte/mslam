#pragma once

// What bench_slam prints about a run and the rows of its --trajectory CSV,
// described in the readme (see bench_slam.cc). bench_threads.py,
// localization_truth.py, plot_imu_fusion.py and dense_cloud read these: keep
// the lines, their order and the column names.

#include "bench_slam_options.hh"
#include "mslam/map/Voxel.hh"
#include "mslam/slam/SE3.hh"
#include "mslam/slam/Slam.hh"
#include "mslam/slam/SlamPipeline.hh"
#include "mslam/slam/Transform.hh"
#include "mslam/slam/TumTrajectory.hh"

#include <spdlog/fmt/fmt.h>
#include <tsl/robin_set.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace mslam::bench {

inline double toMs(std::chrono::nanoseconds duration) {
  return std::chrono::duration<double, std::milli>(duration).count();
}

// --- The --trajectory CSV ----------------------------------------------------

inline constexpr const char *k_trajectory_header =
    "timestamp_ns,x,y,z,roll,pitch,yaw,vx,vy,vz,bgx,bgy,bgz,bax,bay,baz,"
    "first_round_mm,first_round_mrad,final_rms_mm,matched_fraction,"
    "sigma_t_max_mm,sigma_r_max_mrad,lidar_share,imu_share,lidar_consistency,"
    "sigma0_mm,loc_t_min,loc_r_min\n";

/// The shares of the IMU groups together (the CSV's imu_share column).
inline double imuShare(const RegistrationConfidence &c) {
  double share = 0.0;
  for (const std::string_view name : {kImuGroup, kImuPriorGroup}) {
    if (const ConfidenceGroup *g = c.group(name)) {
      share += g->share;
    }
  }
  return share;
}

/// Appends the state after a scan and the first-round correction of that scan.
inline void appendTrajectoryRow(std::string &out, std::uint64_t timestamp_ns,
                                const Slam &slam) {
  const auto &s = slam.state();
  out += fmt::format(
      "{},{:.9f},{:.9f},{:.9f},{:.9f},{:.9f},{:.9f},{:.9f},{:.9f},{:.9f},"
      "{:.9f},{:.9f},{:.9f},{:.9f},{:.9f},{:.9f},",
      timestamp_ns, s.position.x(), s.position.y(), s.position.z(),
      s.rotation.x(), s.rotation.y(), s.rotation.z(), s.velocity.x(),
      s.velocity.y(), s.velocity.z(), s.gyro_bias.x(), s.gyro_bias.y(),
      s.gyro_bias.z(), s.accel_bias.x(), s.accel_bias.y(), s.accel_bias.z());
  if (const auto &first = slam.lastFirstRound(); first.valid) {
    out += fmt::format("{:.6f},{:.6f},", 1e3 * first.translation_m,
                       1e3 * first.rotation_rad);
  } else {
    out += ",,";
  }
  if (const auto &fit = slam.lastFit(); fit.valid) {
    out +=
        fmt::format("{:.6f},{:.6f},", 1e3 * fit.rms_m, fit.matchedFraction());
  } else {
    out += ",,";
  }
  // Slam::lastConfidence(); empty when invalid, "inf" for a sigma along a
  // null direction of a degenerate scan.
  if (const auto &c = slam.lastConfidence(); c.valid) {
    out += fmt::format(
        "{:.6f},{:.6f},{:.6f},{:.6f},{:.6f},{:.6f},{:.6g},{:.6g}\n",
        1e3 * c.sigma_translation_max, 1e3 * c.sigma_rotation_max,
        c.lidar().share, imuShare(c), c.lidar().consistency, 1e3 * c.sigma0(),
        c.translationLocalizability(), c.rotationLocalizability());
  } else {
    out += ",,,,,,,\n";
  }
}

// --- The lines of every run --------------------------------------------------

/// `run N`: the scan count, the wall time per stage and the final pose.
inline void printRunLine(int run, const StageTimings &timings, double total_ms,
                         const Pose3D &pose) {
  std::printf("run %d scans=%zu total=%.1f ms | preprocess=%.1f register=%.1f "
              "map_insert=%.1f predict=%.1f | pose=[%.9f %.9f %.9f %.9f "
              "%.9f %.9f]\n",
              run, timings.scans, total_ms, toMs(timings.preprocess),
              toMs(timings.update), toMs(timings.map_insert),
              toMs(timings.predict), pose[0], pose[1], pose[2], pose[3],
              pose[4], pose[5]);
}

inline void printRegistration(const RegistrationStats &stats) {
  std::printf(
      "  registration: imu_path=%zu dead_reckoning=%zu "
      "lidar_only=%zu | first round "
      "(n=%zu) mean %.3f mm / %.3f mrad | final (n=%zu) mean rms %.3f mm, "
      "matched %.1f %% | preintegrated %.3f s\n",
      stats.imu_scans, stats.dead_reckoning_scans, stats.lidar_only_scans,
      stats.first_round_scans, stats.meanFirstRoundTranslationMm(),
      stats.meanFirstRoundRotationMrad(), stats.fit_scans,
      stats.meanFinalRmsMm(), 100.0 * stats.meanMatchedFraction(),
      stats.preintegrated_seconds);
}

/// `imu sync:` and `scan timing:`, both from the synchronizer.
inline void printSync(const ImuSyncStats &sync) {
  std::printf("  imu sync: scans=%zu uncovered=%zu splits=%zu "
              "stale_dropped=%zu overflow_dropped=%zu\n",
              sync.scans, sync.scans_uncovered, sync.splits, sync.stale_dropped,
              sync.overflow_dropped);
  std::printf("  scan timing: scans=%zu points per scan min=%zu max=%zu | "
              "gaps n=%zu, header gap minus the previous scan's "
              "points/points_per_second min=%.4f max=%.4f ms, more than "
              "%.1f ms off: %zu\n",
              sync.scans_seen, sync.points_min, sync.points_max, sync.scan_gaps,
              sync.scan_gap_error_min_ms, sync.scan_gap_error_max_ms,
              ImuScanSynchronizer::kScanGapToleranceMs, sync.scan_gaps_off);
}

inline void printDeskew(const Preprocessor::Stats &prep, bool translation) {
  std::printf("  deskew: translation=%s | scans translated=%zu "
              "rotation_only=%zu without_imu=%zu velocity_clamps=%zu | "
              "points selected=%zu deskewed=%zu\n",
              translation ? "on" : "off", prep.scans_translated,
              prep.scans_rotation_only, prep.scans_deskew_without_imu,
              prep.velocity_clamps, prep.points_selected, prep.points_deskewed);
}

/// The preprocess and register stages split, and the confidence summary.
inline void printSplitsAndConfidence(const SlamPipeline &pipeline,
                                     const Slam &slam,
                                     const ConfidenceSummary &confidence) {
  // The register stage split by registration part; other = what Update()
  // spends outside them (IMU-factor setup, state bookkeeping); the
  // confidence's time is on the confidence line.
  const auto split = slam.registrationTimings();
  const auto split_other = pipeline.timings().update - split.search -
                           split.normals - split.assembly - split.solve -
                           split.confidence;
  std::printf("  preprocess split: deskew=%.1f filter=%.1f ms\n",
              toMs(pipeline.preprocessTimings().deskew),
              toMs(pipeline.preprocessTimings().filter));
  std::printf("  register split: search=%.1f normals=%.1f assembly=%.1f "
              "solve=%.1f other=%.1f ms\n",
              toMs(split.search), toMs(split.normals), toMs(split.assembly),
              toMs(split.solve), toMs(split_other));
  // Over the scans the pipeline registered (ConfidenceMonitor): mapping
  // without the seeds, localization in Tracking only.
  // The time is per Update() (every registration, Lost scans included).
  const auto &stats = slam.registrationStats();
  const std::size_t updates =
      stats.imu_scans + stats.dead_reckoning_scans + stats.lidar_only_scans;
  std::printf("  confidence: %s | time %.1f ms (%.1f us per scan)\n",
              formatConfidenceSummary(confidence).c_str(),
              toMs(split.confidence),
              updates == 0 ? 0.0
                           : 1e3 * toMs(split.confidence) /
                                 static_cast<double>(updates));
}

// --- Localization and switches -----------------------------------------------

/// The `switch:` line of one request: what it came to and how far the
/// published pose jumped from @p before to @p after.
inline void printSwitch(const ModeSwitch &request, const ModeChange &change,
                        const Eigen::Affine3d &before,
                        const Eigen::Affine3d &after) {
  const Eigen::Affine3d jump = before.inverse() * after;
  const Eigen::AngleAxisd turn(jump.linear());
  std::printf("  switch: scan=%zu to=%s result=%s", request.scan,
              toString(request.mode).data(),
              change.switched()  ? "switched"
              : change.refused() ? "refused"
                                 : "no-op");
  if (change.refused()) {
    std::printf(" (%s)", change.reason.c_str());
  }
  if (change.switched() && request.mode == SlamMode::Localization) {
    std::printf(" | frozen map built in %.1f ms: %zu points, %zu voxels",
                change.build_ms, change.map_points, change.map_voxels);
  }
  std::printf(" | pose jump %.3f mm / %.3f mrad\n",
              1e3 * jump.translation().norm(), 1e3 * std::abs(turn.angle()));
}

/// Localization: what the Localizer did, in one line.
inline void printLocalization(const SlamPipeline &pipeline,
                              const SlamConfiguration &config) {
  const Localizer &localizer = *pipeline.localizer();
  const auto &c = localizer.counters();
  const auto &m = localizer.map().statistics();
  const auto scan_text = [](const std::optional<std::size_t> &scan) {
    return scan ? std::to_string(*scan) : std::string("none");
  };
  const LocalizerOutput out = localizer.output();
  std::printf(
      "  localization: state=%s map=%s | windows=%zu restarts=%zu accepted=%zu "
      "discarded=%zu gave_up=%zu | accepted_at_scan=%s confirmed_at_scan=%s | "
      "tracked=%zu lost=%zu lost_runs=%zu longest_lost_run=%zu | map "
      "points=%zu voxels=%zu hash=%s | final pose=[%.9f %.9f %.9f]\n",
      toString(localizer.state()).data(), config.localization.map.c_str(),
      c.windows_aligned, c.restarts, c.accepted, c.discarded_acceptances,
      c.gave_up, scan_text(pipeline.localizationAcceptedScan()).c_str(),
      scan_text(pipeline.localizationConfirmedScan()).c_str(), c.tracked_scans,
      c.lost_scans, c.lost_runs, c.longest_lost_run, m.points_kept, m.voxels,
      pipeline.localizationMapHash().c_str(), out.pose.translation().x(),
      out.pose.translation().y(), out.pose.translation().z());
  if (const auto &alignment = localizer.lastAlignment()) {
    std::printf("  localization alignment: reason=%s matched=%.1f %% "
                "rms=%.2f mm uniqueness=%.2f information translation=%.4f "
                "rotation=%.4f m^2 | alignment time total=%.1f ms (coarse "
                "%.1f, fine %.1f)\n",
                toString(alignment->reason).data(),
                100.0 * alignment->fit.matchedFraction(),
                1e3 * alignment->fit.rms_m, alignment->uniqueness,
                alignment->translation_information,
                alignment->rotation_information, alignment->times.total_ms,
                alignment->times.coarse_ms, alignment->times.fine_ms);
  }
}

/// Localization: what the normal caches of the tracking registrations did over
/// the run (the cache is kept while the map's content version is unchanged).
/// entries / MB are the state at the end, the MB the capacity (the peak). The
/// global aligner's workspaces are not included.
inline void printNormalCache(const NormalCacheStatistics &cache) {
  std::printf("  normal cache: begins=%zu kept=%zu reset=%zu over_cap=%zu | "
              "entries=%zu bytes=%.2f MB\n",
              cache.begins, cache.kept, cache.resets, cache.over_cap,
              cache.entries, static_cast<double>(cache.bytes) / 1e6);
}

/// The `modes:` line of a run with switches.
inline void printModes(const SlamPipeline &pipeline) {
  std::printf("  modes:");
  for (const auto &segment : pipeline.modeSegments()) {
    std::printf(" %s from %s;", toString(segment.mode).data(),
                segment.start_ns ? std::to_string(*segment.start_ns).c_str()
                                 : "(no scan)");
  }
  std::printf(" switch time %.1f ms\n", toMs(pipeline.timings().mode_switch));
}

// --- Pose graph --------------------------------------------------------------

inline double median(std::vector<double> values) {
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  return values[values.size() / 2];
}

inline double minimum(const std::vector<double> &values) {
  return *std::min_element(values.begin(), values.end());
}

inline double maximum(const std::vector<double> &values) {
  return *std::max_element(values.begin(), values.end());
}

/// `loops:`, nothing without a loop edge.
inline void printLoops(const PoseGraphResult &graph) {
  std::vector<double> gaps;
  std::vector<double> rms;
  std::vector<double> matched;
  for (const auto &edge : graph.edges) {
    if (edge.kind == EdgeKind::Loop) {
      gaps.push_back(static_cast<double>(edge.to - edge.from));
      rms.push_back(1e3 * edge.verify_rms);
      matched.push_back(100.0 * edge.verify_matched_fraction);
    }
  }
  if (gaps.empty()) {
    return;
  }
  std::printf("  loops: gap min/median/max=%.0f/%.0f/%.0f keyframes | rms "
              "%.1f/%.1f/%.1f mm | matched %.1f/%.1f/%.1f %%\n",
              minimum(gaps), median(gaps), maximum(gaps), minimum(rms),
              median(rms), maximum(rms), minimum(matched), median(matched),
              maximum(matched));
}

/// `map:`, the duplication of the published map: the keyframe clouds as
/// StreamKeyframes and the final map re-send publish them (what --save-map
/// writes after finish()), counted against the distinct map-frame voxels they
/// fill. `per_cloud_voxels` sums each keyframe's own distinct voxels, so
/// published / per_cloud_voxels is the mean points per voxel (up to
/// map.max_points_per_voxel) and per_cloud_voxels / distinct is the overlap
/// between keyframes (about 1 when each voxel is published once).
inline void printMapOverlap(const PoseGraphResult &graph, double voxel_size) {
  std::size_t published = 0;
  std::size_t per_cloud_voxels = 0;
  std::size_t largest_cloud = 0;
  tsl::robin_set<Voxel3> voxels;
  const auto inverse = static_cast<float>(1.0 / voxel_size);
  for (const auto &cloud : graph.map_clouds) {
    published += cloud->size();
    largest_cloud = std::max(largest_cloud, cloud->size());
    tsl::robin_set<Voxel3> own;
    for (const auto &point : *cloud) {
      const auto voxel = PointToVoxel(point, inverse);
      own.insert(voxel);
      voxels.insert(voxel);
    }
    per_cloud_voxels += own.size();
  }
  const auto ratio = [](std::size_t a, std::size_t b) {
    return b == 0 ? 0.0 : static_cast<double>(a) / static_cast<double>(b);
  };
  std::printf("  map: published=%zu points, distinct voxels=%zu (%.3f m), "
              "points per voxel=%.3f, keyframe overlap=%.3f | largest keyframe "
              "cloud=%zu points | keyframe views=%zu points\n",
              published, voxels.size(), voxel_size,
              ratio(published, per_cloud_voxels),
              ratio(per_cloud_voxels, voxels.size()), largest_cloud,
              graph.stats.view_points);
}

/// The final pose in the odom and in the corrected map frame.
inline void printFrames(const SlamPipeline &pipeline, const Slam &slam) {
  const Eigen::Affine3d odom = slam.getTransform();
  const Eigen::Affine3d map = pipeline.mapFromOdom() * odom;
  const Pose3D odom_pose = slam.getPose();
  const Eigen::Matrix3d map_rotation = map.linear();
  const Eigen::Vector3d map_euler = rotationToEuler(map_rotation);
  const Eigen::Vector3d map_position = map.translation();
  std::printf("  pose odom=[%.9f %.9f %.9f %.9f %.9f %.9f]\n"
              "  pose map =[%.9f %.9f %.9f %.9f %.9f %.9f]\n"
              "  distance odom-map=%.4f m | from origin: odom=%.4f m "
              "map=%.4f m\n",
              odom_pose[0], odom_pose[1], odom_pose[2], odom_pose[3],
              odom_pose[4], odom_pose[5], map_position.x(), map_position.y(),
              map_position.z(), map_euler.x(), map_euler.y(), map_euler.z(),
              (odom.translation() - map_position).norm(),
              odom.translation().norm(), map_position.norm());
}

/// Pose-graph strategy: the back end's counters, its loops, the published map
/// and the final pose in both frames.
inline void printPoseGraph(const PoseGraphResult &graph,
                           const SlamPipeline &pipeline, const Slam &slam,
                           double voxel_size) {
  const auto &s = graph.stats;
  std::printf("  pose_graph: keyframes=%zu odometry_edges=%zu "
              "loop_attempts=%zu accepted=%zu rejected=%zu optimizations=%zu "
              "map_resends=%zu | backend=%.1f ms (optimizer %.1f ms)\n",
              s.keyframes, s.odometry_edges,
              s.candidates_accepted + s.candidates_rejected,
              s.candidates_accepted, s.candidates_rejected, s.optimizations,
              pipeline.timings().map_resends, toMs(pipeline.timings().backend),
              1e3 * s.optimizer_seconds);
  printLoops(graph);
  printMapOverlap(graph, voxel_size);
  printFrames(pipeline, slam);
}

/// Pose-graph strategy: how far the keyframe correction jumps between
/// neighbouring scans at a keyframe boundary. At the first scan s of each
/// keyframe k >= 1 it is
/// `se3Log((T_map(s-1)^-1 T_map(s)) * (T_odom(s-1)^-1 T_odom(s))^-1)`: the
/// motion the map-frame trajectory has between the two scans that the odometry
/// does not. Not the correction itself: a rotation difference moves a point at
/// distance |p| by dtheta * |p|.
inline void printSeams(std::span<const ScanRecord> records,
                       std::span<const StampedPose> map) {
  std::vector<double> translation_mm;
  std::vector<double> rotation_mrad;
  for (std::size_t s = 1; s < records.size(); ++s) {
    if (records[s].keyframe_id < 1 ||
        records[s].keyframe_id == records[s - 1].keyframe_id) {
      continue;
    }
    const Eigen::Affine3d map_step =
        inverseRigid(map[s - 1].pose) * map[s].pose;
    const Eigen::Affine3d odom_step =
        inverseRigid(records[s - 1].T_odom_scan) * records[s].T_odom_scan;
    const Vector6d seam =
        se3Log(Eigen::Affine3d(map_step * inverseRigid(odom_step)));
    translation_mm.push_back(1e3 * seam.head<3>().norm());
    rotation_mrad.push_back(1e3 * seam.tail<3>().norm());
  }
  if (translation_mm.empty()) {
    std::printf("  seams: n=0\n");
    return;
  }
  std::printf("  seams: n=%zu | translation %.3f/%.3f/%.3f mm | rotation "
              "%.3f/%.3f/%.3f mrad (min/median/max)\n",
              translation_mm.size(), minimum(translation_mm),
              median(translation_mm), maximum(translation_mm),
              minimum(rotation_mrad), median(rotation_mrad),
              maximum(rotation_mrad));
}

} // namespace mslam::bench
