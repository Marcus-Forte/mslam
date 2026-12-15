// Deterministic offline replay benchmark.
//
// Reads a .pbscan recording synchronously and feeds it to the same
// SlamPipeline the live SlamRunner uses (IMU prediction, preprocessing,
// registration, map insertion), as fast as possible and with logging off. The
// result is reproducible run to run, unlike the timer-driven integration test,
// so it can be used to compare builds: the final pose must match to the digit
// for a pure refactor.
//
//   bench_slam <config.jsonc> <recording.pbscan> [repeats] [--save-map out.ply]
//              [--imu-fusion <preintegration_factor|dead_reckoning>]
//              [--deskew-translation <on|off>]
//              [--trajectory out.csv] [--tum out.tum] [--threads <n>]
//              [--strategy <odometry|pose_graph>]
//              [--mode <mapping|localization>] [--map <map.ply>]
//              [--initial-pose x,y,z,heading]
//              [--switch <scan>=<mode>[,<scan>=<mode>...]]
//
// Prints one line per run: the scan count, the total and per-stage wall time
// in milliseconds and the final pose. It is not registered with CTest.
//
// --save-map writes the final accumulated map (every map increment the
// pipeline published, concatenated: what SlamServer::GetMap serves, not the
// bounded registration map) as a binary PLY. With repeats > 1 the map of the
// LAST run is written; the output file is opened before the first run, so an
// unwritable path fails immediately. The option may appear anywhere.
//
// --imu-fusion overrides slam.imu_fusion of the config, so one config serves
// both ways of using the IMU: the preintegration factor in the joint
// optimization, or dead reckoning that only seeds a pose-only registration.
//
// --deskew-translation overrides preprocessor.deskew_translation of the config
// (also in the header of --tum), so one binary and one config give an A/B of
// the rotation-only deskew against the rotation and translation deskew. The
// config's own value is on unless it says false, whenever deskew, imu and
// points_per_second > 0 allow it; "on" is refused when one of them is off.
//
// Besides the pose lines, a run prints `registration:` (IMU-path and LiDAR-only
// scan counts, the mean first-round correction, and the mean final point-to-
// plane RMS in mm and the mean matched fraction of the scans: the last round's
// constraints at the final pose, Slam::lastFit()), `imu sync:`, `scan timing:`
// (points per scan and the gap between scan stamps against the previous scan's
// points / points_per_second: the packet-loss and clock audit), `deskew:`
// (the Preprocessor counters) and `confidence:` (Slam::lastConfidence() over
// the registered scans, exact, from the samples the output collects: the
// median / p90 / max of the largest sensor position and rotation sigma, the
// LiDAR share, c_L, sigma0, the smallest LiDAR localizability and its scan,
// the scans below the localizability gates, each group's median pose share,
// and the time the confidence took).
//
// --trajectory writes a CSV with one row per registered scan (last run only,
// opened before the first run like --save-map; the first
// SlamPipeline::kInitScans scans only seed the map and have no row): the scan
// timestamp (ns), the pose (x y z roll pitch yaw), velocity, gyro bias and
// accel bias after the scan, and the first registration round's correction in
// mm and mrad (empty when that round found no correspondences) and, last, the
// final point-to-plane RMS in mm and the matched fraction (empty when no round
// found constraints), then the confidence (empty when invalid): sigma_t_max_mm,
// sigma_r_max_mrad, lidar_share, imu_share, lidar_consistency, sigma0_mm,
// loc_t_min, loc_r_min. Readers take the columns by name. tools:
// test/plot_imu_fusion.py, dense_cloud.
//
// --tum writes the trajectory in the TUM format (`t x y z qx qy qz qw`, t =
// the scan's last point, one row per scan including the seed scans): the
// poses of SlamPipeline::scanRecords() resolved against the final pose-graph
// result, so with the pose graph they are in the loop-corrected map frame
// (docs/arch.md, "Trajectory export"; readme). Last run only, opened before the
// first run like --save-map, written after finish(). The config must have
// preprocessor.points_per_second > 0 and the LiDAR on. With the pose graph a
// `seams:` line follows: how far the correction jumps between the last scan of
// a keyframe and the first of the next (min / median / max).
//
// --threads overrides slam.num_threads of the config (1 sequential, 0 every
// hardware thread). The pose must not depend on it.
//
// --log-level shows the log at that level (the run is silent otherwise); with
// the pose graph each optimization logs its error in physical units at info.
//
// --mode overrides slam.mode of the config (mapping or localization, the start
// mode). --map <file.ply> names the map to localize in: it overrides
// localization.map (a relative path is relative to the working directory) and
// implies --mode localization (an error with --mode mapping). --initial-pose
// x,y,z,heading (m, rad, in the map's frame) overrides
// localization.initial_pose and needs a localization start. The localization
// block is validated after the overrides.
//
// A localization run loads the map with loadLocalizationMap() (before the
// timer starts, once per run), builds the Slam on its frozen fine map and
// replays the recording from the sensor's first scan: Initializing (still
// window, alignment), then Tracking. --trajectory has a row only for a scan
// that was tracked (SlamPipeline::lastScanTracked(); the scans of the
// initialization window have their rows in --tum only, written when the
// acceptance is confirmed). The run prints a `localization:` line: windows
// aligned, the scans at which the acceptance was made and confirmed (1-based),
// tracked and Lost scans, the longest Lost run, the accepted fit (matched
// fraction, RMS, uniqueness, translation and rotation information), the map's
// size and the alignment time. The TUM header names the map file and its hash.
// --save-map writes the published map (the loaded one, unchanged).
//
// --switch drives SlamPipeline::setMode() deterministically: `400=localization,
// 800=mapping` switches before the 400th processed scan (1-based, counted from
// the first scan of the recording) and again before the 800th, in order
// (strictly increasing). Each switch prints one `switch:` line: the scan, the
// result (switched, no-op or refused with its reason: the run goes on), the
// build time of the frozen map with its points and voxels, and the jump of the
// published pose across the switch in mm / mrad (with the pose graph it
// includes what the final drain of the back end moved). Without --switch the
// output is unchanged. With switches the final line `modes:` lists the
// segments. A localization start can switch to mapping and back as well.
//
// A run that localized (a localization start or any --switch) also prints a
// `normal cache:` line: how often the tracking registrations kept their
// surface-normal cache from one scan to the next (the map's content version
// unchanged) and how often a new map or version, or the size cap, dropped it,
// and the cache's entries and memory at the end. Mapping runs print nothing.
//
// --strategy overrides slam.strategy. With pose_graph the run ends with
// SlamPipeline::finish() (the open keyframe joins the graph and the back end
// drains), and extra lines follow the usual ones: the back end's counters and
// the final pose in the odom frame (it must equal the odometry run's) and in
// the corrected map frame. --save-map then writes the keyframe-rendered map of
// that final result, last keyframe included.
#include "msensor/conversions/lidar_imu_conversions.hh"
#include "msensor/recorder/scan_player.hh"
#include "mslam/config/JsonConfig.hh"
#include "mslam/map/Voxel.hh"
#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/LocalizationMapLoader.hh"
#include "mslam/slam/MapProvenance.hh"
#include "mslam/slam/PointCloudIO.hh"
#include "mslam/slam/SE3.hh"
#include "mslam/slam/Slam.hh"
#include "mslam/slam/SlamOutput.hh"
#include "mslam/slam/SlamPipeline.hh"
#include "mslam/slam/Transform.hh"
#include "mslam/slam/TumTrajectory.hh"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <exception>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <tsl/robin_set.h>
#include <vector>

#include <spdlog/fmt/fmt.h>

namespace {

using Clock = std::chrono::steady_clock;

double toMs(std::chrono::nanoseconds duration) {
  return std::chrono::duration<double, std::milli>(duration).count();
}

/// Keeps every map increment, in order (what SlamServer::map_history_ holds).
/// The chunks are moved in, so the per-scan cost does not depend on the map
/// size. Pose and transformed scan are ignored.
/// The run's output: the published map increments (only with --save-map)
/// and every registered scan's confidence sample, from which the `confidence:`
/// line is computed exactly (the pipeline's monitor keeps bounded statistics
/// only).
class BenchOutput final : public mslam::ISlamOutput {
public:
  BenchOutput(bool collect_map, const mslam::LocalizabilityGates &gates)
      : collect_map_(collect_map), gates_(gates) {}

  void updatePose(const mslam::Pose3D &) override {}
  void updateTransformedScan(mslam::PointCloud) override {}
  void updateMapIncrement(mslam::PointCloud increment) override {
    if (collect_map_) {
      chunks_.push_back(std::move(increment));
    }
  }
  void updateMapIncrement(
      std::shared_ptr<const mslam::PointCloud> increment) override {
    if (collect_map_) {
      chunks_.push_back(*increment);
    }
  }
  void updateConfidence(const mslam::ConfidenceStatus &status) override {
    if (status.scan) {
      samples_.push_back(
          mslam::toConfidenceSample(status.scan->scan, status.scan->stamp_ns,
                                    status.scan->confidence, gates_, ids_));
    }
  }
  /// The map only: the confidence covers the whole run, as the monitor's.
  void reset() override { chunks_.clear(); }

  std::span<const mslam::PointCloud> chunks() const { return chunks_; }
  mslam::ConfidenceSummary confidenceSummary() const {
    return mslam::summarize(samples_, ids_.names(), gates_);
  }

private:
  bool collect_map_;
  mslam::LocalizabilityGates gates_;
  std::vector<mslam::PointCloud> chunks_;
  mslam::ConfidenceGroupIds ids_;
  std::vector<mslam::ConfidenceSample> samples_;
};

const char *const k_trajectory_header =
    "timestamp_ns,x,y,z,roll,pitch,yaw,vx,vy,vz,bgx,bgy,bgz,bax,bay,baz,"
    "first_round_mm,first_round_mrad,final_rms_mm,matched_fraction,"
    "sigma_t_max_mm,sigma_r_max_mrad,lidar_share,imu_share,lidar_consistency,"
    "sigma0_mm,loc_t_min,loc_r_min\n";

/// The shares of the IMU groups together (the CSV's imu_share column).
double imuShare(const mslam::RegistrationConfidence &c) {
  double share = 0.0;
  for (const std::string_view name :
       {mslam::kImuGroup, mslam::kImuPriorGroup}) {
    if (const mslam::ConfidenceGroup *g = c.group(name)) {
      share += g->share;
    }
  }
  return share;
}

/// Appends the state after a scan and the first-round correction of that scan.
void appendTrajectoryRow(std::string &out, std::uint64_t timestamp_ns,
                         const mslam::Slam &slam) {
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

double distance(const Eigen::Vector3d &a, const Eigen::Vector3d &b) {
  return (a - b).norm();
}

double median(std::vector<double> values) {
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  return values[values.size() / 2];
}

/// Localization: what the Localizer did, in one line (see the file comment).
void printLocalization(const mslam::SlamPipeline &pipeline,
                       const mslam::SlamConfiguration &config) {
  const mslam::Localizer &localizer = *pipeline.localizer();
  const auto &c = localizer.counters();
  const auto &m = localizer.map().statistics();
  const auto scan_text = [](const std::optional<std::size_t> &scan) {
    return scan ? std::to_string(*scan) : std::string("none");
  };
  const mslam::LocalizerOutput out = localizer.output();
  std::printf(
      "  localization: state=%s map=%s | windows=%zu restarts=%zu accepted=%zu "
      "discarded=%zu gave_up=%zu | accepted_at_scan=%s confirmed_at_scan=%s | "
      "tracked=%zu lost=%zu lost_runs=%zu longest_lost_run=%zu | map "
      "points=%zu voxels=%zu hash=%s | final pose=[%.9f %.9f %.9f]\n",
      mslam::toString(localizer.state()).data(),
      config.localization.map.c_str(), c.windows_aligned, c.restarts,
      c.accepted, c.discarded_acceptances, c.gave_up,
      scan_text(pipeline.localizationAcceptedScan()).c_str(),
      scan_text(pipeline.localizationConfirmedScan()).c_str(), c.tracked_scans,
      c.lost_scans, c.lost_runs, c.longest_lost_run, m.points_kept, m.voxels,
      pipeline.localizationMapHash().c_str(), out.pose.translation().x(),
      out.pose.translation().y(), out.pose.translation().z());
  if (const auto &alignment = localizer.lastAlignment()) {
    std::printf("  localization alignment: reason=%s matched=%.1f %% "
                "rms=%.2f mm uniqueness=%.2f information translation=%.4f "
                "rotation=%.4f m^2 | alignment time total=%.1f ms (coarse "
                "%.1f, fine %.1f)\n",
                mslam::toString(alignment->reason).data(),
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
void printNormalCache(const mslam::NormalCacheStatistics &cache) {
  std::printf("  normal cache: begins=%zu kept=%zu reset=%zu over_cap=%zu | "
              "entries=%zu bytes=%.2f MB\n",
              cache.begins, cache.kept, cache.resets, cache.over_cap,
              cache.entries, static_cast<double>(cache.bytes) / 1e6);
}

struct ModeSwitch {
  std::size_t scan = 0; ///< 1-based processed scan the switch comes before
  mslam::SlamMode mode = mslam::SlamMode::Mapping;
};

/// Parses `400=localization,800=mapping`; nullopt when malformed or not
/// strictly increasing.
std::optional<std::vector<ModeSwitch>> parseSwitches(std::string_view text) {
  std::vector<ModeSwitch> out;
  while (!text.empty()) {
    const auto comma = text.find(',');
    const std::string_view item = text.substr(0, comma);
    text = comma == std::string_view::npos ? std::string_view{}
                                           : text.substr(comma + 1);
    const auto eq = item.find('=');
    if (eq == std::string_view::npos || eq == 0) {
      return std::nullopt;
    }
    ModeSwitch entry;
    const std::string_view number = item.substr(0, eq);
    const auto [end, ec] = std::from_chars(
        number.data(), number.data() + number.size(), entry.scan);
    if (ec != std::errc{} || end != number.data() + number.size() ||
        entry.scan == 0) {
      return std::nullopt;
    }
    const auto mode = mslam::parseSlamMode(std::string(item.substr(eq + 1)));
    if (!mode || (!out.empty() && entry.scan <= out.back().scan)) {
      return std::nullopt;
    }
    entry.mode = *mode;
    out.push_back(entry);
  }
  if (out.empty()) {
    return std::nullopt;
  }
  return out;
}

/// The pose the output shows: the map pose (with the pose graph the odom pose
/// corrected by T_map_odom).
Eigen::Affine3d publishedPose(const mslam::SlamPipeline &pipeline,
                              const mslam::Slam &slam) {
  return Eigen::Affine3d(pipeline.mapFromOdom() * slam.getTransform());
}

/// Pose-graph strategy: the back end's counters and the final pose in both
/// frames.
void printPoseGraph(const mslam::PoseGraphResult &graph,
                    const mslam::SlamPipeline &pipeline,
                    const mslam::Slam &slam, const mslam::StageTimings &timings,
                    double voxel_size) {
  const auto &s = graph.stats;
  std::printf("  pose_graph: keyframes=%zu odometry_edges=%zu "
              "loop_attempts=%zu accepted=%zu rejected=%zu optimizations=%zu "
              "map_resends=%zu | backend=%.1f ms (optimizer %.1f ms)\n",
              s.keyframes, s.odometry_edges,
              s.candidates_accepted + s.candidates_rejected,
              s.candidates_accepted, s.candidates_rejected, s.optimizations,
              timings.map_resends, toMs(timings.backend),
              1e3 * s.optimizer_seconds);

  std::vector<double> gaps;
  std::vector<double> rms;
  std::vector<double> matched;
  for (const auto &edge : graph.edges) {
    if (edge.kind == mslam::EdgeKind::Loop) {
      gaps.push_back(static_cast<double>(edge.to - edge.from));
      rms.push_back(1e3 * edge.verify_rms);
      matched.push_back(100.0 * edge.verify_matched_fraction);
    }
  }
  if (!gaps.empty()) {
    const auto range = [](const std::vector<double> &v) {
      return std::make_pair(*std::min_element(v.begin(), v.end()),
                            *std::max_element(v.begin(), v.end()));
    };
    const auto [g0, g1] = range(gaps);
    const auto [r0, r1] = range(rms);
    const auto [m0, m1] = range(matched);
    std::printf("  loops: gap min/median/max=%.0f/%.0f/%.0f keyframes | rms "
                "%.1f/%.1f/%.1f mm | matched %.1f/%.1f/%.1f %%\n",
                g0, median(gaps), g1, r0, median(rms), r1, m0, median(matched),
                m1);
  }

  // Duplication of the published map: the keyframe clouds as StreamKeyframes
  // and the final map re-send publish them (what --save-map writes after
  // finish()), counted against the distinct map-frame voxels they fill.
  // `per_cloud_voxels` sums each keyframe's own distinct voxels, so published /
  // per_cloud_voxels is the mean points per voxel (up to
  // map.max_points_per_voxel) and per_cloud_voxels / distinct is the overlap
  // between keyframes (about 1 when each voxel is published once).
  std::size_t published = 0;
  std::size_t per_cloud_voxels = 0;
  std::size_t largest_cloud = 0;
  tsl::robin_set<mslam::Voxel3> voxels;
  const auto inverse = static_cast<float>(1.0 / voxel_size);
  for (const auto &cloud : graph.map_clouds) {
    published += cloud->size();
    largest_cloud = std::max(largest_cloud, cloud->size());
    tsl::robin_set<mslam::Voxel3> own;
    for (const auto &point : *cloud) {
      const auto voxel = mslam::PointToVoxel(point, inverse);
      own.insert(voxel);
      voxels.insert(voxel);
    }
    per_cloud_voxels += own.size();
  }
  const auto ratio = [](std::size_t a, std::size_t b) {
    return b == 0 ? 0.0 : static_cast<double>(a) / static_cast<double>(b);
  };
  std::printf(
      "  map: published=%zu points, distinct voxels=%zu (%.3f m), "
      "points per voxel=%.3f, keyframe overlap=%.3f | largest keyframe "
      "cloud=%zu points | keyframe views=%zu points\n",
      published, voxels.size(), voxel_size, ratio(published, per_cloud_voxels),
      ratio(per_cloud_voxels, voxels.size()), largest_cloud, s.view_points);

  const Eigen::Affine3d odom = slam.getTransform();
  const Eigen::Affine3d map = pipeline.mapFromOdom() * odom;
  const mslam::Pose3D odom_pose = slam.getPose();
  const Eigen::Matrix3d map_rotation = map.linear();
  const Eigen::Vector3d map_euler = mslam::rotationToEuler(map_rotation);
  const Eigen::Vector3d map_position = map.translation();
  std::printf("  pose odom=[%.9f %.9f %.9f %.9f %.9f %.9f]\n"
              "  pose map =[%.9f %.9f %.9f %.9f %.9f %.9f]\n"
              "  distance odom-map=%.4f m | from origin: odom=%.4f m "
              "map=%.4f m\n",
              odom_pose[0], odom_pose[1], odom_pose[2], odom_pose[3],
              odom_pose[4], odom_pose[5], map_position.x(), map_position.y(),
              map_position.z(), map_euler.x(), map_euler.y(), map_euler.z(),
              distance(odom.translation(), map_position),
              odom.translation().norm(), map_position.norm());
}

/// Pose-graph strategy: how far the keyframe correction jumps between
/// neighbouring scans at a keyframe boundary. At the first scan s of each
/// keyframe k >= 1 it is
/// `se3Log((T_map(s-1)^-1 T_map(s)) * (T_odom(s-1)^-1 T_odom(s))^-1)`: the
/// motion the map-frame trajectory has between the two scans that the odometry
/// does not. Not the correction itself: a rotation difference moves a point at
/// distance |p| by dtheta * |p|.
void printSeams(std::span<const mslam::ScanRecord> records,
                std::span<const mslam::StampedPose> map) {
  std::vector<double> translation_mm;
  std::vector<double> rotation_mrad;
  for (std::size_t s = 1; s < records.size(); ++s) {
    if (records[s].keyframe_id < 1 ||
        records[s].keyframe_id == records[s - 1].keyframe_id) {
      continue;
    }
    const Eigen::Affine3d map_step =
        mslam::inverseRigid(map[s - 1].pose) * map[s].pose;
    const Eigen::Affine3d odom_step =
        mslam::inverseRigid(records[s - 1].T_odom_scan) *
        records[s].T_odom_scan;
    const mslam::Vector6d seam = mslam::se3Log(
        Eigen::Affine3d(map_step * mslam::inverseRigid(odom_step)));
    translation_mm.push_back(1e3 * seam.head<3>().norm());
    rotation_mrad.push_back(1e3 * seam.tail<3>().norm());
  }
  if (translation_mm.empty()) {
    std::printf("  seams: n=0\n");
    return;
  }
  const auto min = [](const std::vector<double> &v) {
    return *std::min_element(v.begin(), v.end());
  };
  const auto max = [](const std::vector<double> &v) {
    return *std::max_element(v.begin(), v.end());
  };
  std::printf("  seams: n=%zu | translation %.3f/%.3f/%.3f mm | rotation "
              "%.3f/%.3f/%.3f mrad (min/median/max)\n",
              translation_mm.size(), min(translation_mm),
              median(translation_mm), max(translation_mm), min(rotation_mrad),
              median(rotation_mrad), max(rotation_mrad));
}

int usage(const char *program) {
  std::fprintf(stderr,
               "usage: %s config.jsonc recording.pbscan [repeats] "
               "[--save-map out.ply] "
               "[--imu-fusion preintegration_factor|dead_reckoning] "
               "[--deskew-translation on|off] "
               "[--trajectory out.csv] [--tum out.tum] [--threads n] "
               "[--strategy odometry|pose_graph] "
               "[--mode mapping|localization] [--map map.ply] "
               "[--initial-pose x,y,z,heading] "
               "[--switch scan=mode[,scan=mode...]] "
               "[--log-level level]\n"
               "  --save-map writes the final map (all published increments) "
               "of the last run\n"
               "  --imu-fusion overrides slam.imu_fusion of the config\n"
               "  --deskew-translation overrides "
               "preprocessor.deskew_translation of the config (on by default "
               "when deskew, imu and points_per_second allow it)\n"
               "  --threads overrides slam.num_threads of the config "
               "(1 sequential, 0 all hardware threads)\n"
               "  --trajectory writes one CSV row per registered scan "
               "(last run)\n"
               "  --tum writes the loop-corrected trajectory in the TUM "
               "format, one row per scan (last run)\n"
               "  --strategy overrides slam.strategy of the config\n"
               "  --mode overrides slam.mode of the config (the start mode)\n"
               "  --map is the map (PLY) to localize in; overrides "
               "localization.map and implies --mode localization\n"
               "  --initial-pose x,y,z,heading (m, rad, map frame) overrides "
               "localization.initial_pose; needs a localization start\n"
               "  --switch 400=localization,800=mapping switches the mode "
               "before the given (1-based) processed scans; a refused switch "
               "is printed and the run goes on\n"
               "  --log-level trace|debug|info|warning|error shows the log "
               "(default: off)\n",
               program);
  return 1;
}

} // namespace

static int runBench(int argc, char **argv) {
  std::vector<const char *> positional;
  std::string save_map_path;
  bool save_map = false;
  std::string trajectory_path;
  bool save_trajectory = false;
  std::string tum_path;
  bool save_tum = false;
  std::optional<mslam::ImuFusion> imu_fusion;
  std::optional<bool> deskew_translation;
  std::optional<unsigned> num_threads;
  std::optional<mslam::SlamStrategy> strategy;
  std::vector<ModeSwitch> switches;
  mslam::LocalizationOverrides localization;
  std::optional<spdlog::level::level_enum> log_level;
  for (int i = 1; i < argc; ++i) {
    const std::string_view arg = argv[i];
    if (arg == "--save-map") {
      if (i + 1 >= argc) {
        return usage(argv[0]);
      }
      save_map_path = argv[++i];
      save_map = true;
    } else if (arg == "--trajectory") {
      if (i + 1 >= argc) {
        return usage(argv[0]);
      }
      trajectory_path = argv[++i];
      save_trajectory = true;
    } else if (arg == "--tum") {
      if (i + 1 >= argc) {
        return usage(argv[0]);
      }
      tum_path = argv[++i];
      save_tum = true;
    } else if (arg == "--imu-fusion") {
      if (i + 1 >= argc) {
        return usage(argv[0]);
      }
      const std::string_view value = argv[++i];
      if (value == mslam::toString(mslam::ImuFusion::PreintegrationFactor)) {
        imu_fusion = mslam::ImuFusion::PreintegrationFactor;
      } else if (value == mslam::toString(mslam::ImuFusion::DeadReckoning)) {
        imu_fusion = mslam::ImuFusion::DeadReckoning;
      } else {
        std::fprintf(stderr, "error: invalid --imu-fusion %s\n", argv[i]);
        return usage(argv[0]);
      }
    } else if (arg == "--deskew-translation") {
      if (i + 1 >= argc) {
        return usage(argv[0]);
      }
      const std::string_view value = argv[++i];
      if (value == "on") {
        deskew_translation = true;
      } else if (value == "off") {
        deskew_translation = false;
      } else {
        std::fprintf(stderr, "error: invalid --deskew-translation %s\n",
                     argv[i]);
        return usage(argv[0]);
      }
    } else if (arg == "--strategy") {
      if (i + 1 >= argc) {
        return usage(argv[0]);
      }
      strategy = mslam::parseSlamStrategy(argv[++i]);
      if (!strategy) {
        std::fprintf(stderr, "error: invalid --strategy %s\n", argv[i]);
        return usage(argv[0]);
      }
    } else if (arg == "--switch") {
      if (i + 1 >= argc) {
        return usage(argv[0]);
      }
      auto parsed = parseSwitches(argv[++i]);
      if (!parsed) {
        std::fprintf(stderr,
                     "error: invalid --switch %s: expected "
                     "<scan>=<mapping|localization>[,...] with 1-based, "
                     "strictly increasing scans\n",
                     argv[i]);
        return usage(argv[0]);
      }
      switches = std::move(*parsed);
    } else if (arg == "--mode") {
      if (i + 1 >= argc) {
        return usage(argv[0]);
      }
      localization.mode = mslam::parseSlamMode(argv[++i]);
      if (!localization.mode) {
        std::fprintf(stderr, "error: invalid --mode %s\n", argv[i]);
        return usage(argv[0]);
      }
    } else if (arg == "--map") {
      if (i + 1 >= argc) {
        return usage(argv[0]);
      }
      localization.map = argv[++i];
    } else if (arg == "--initial-pose") {
      if (i + 1 >= argc) {
        return usage(argv[0]);
      }
      localization.initial_pose = mslam::parseInitialPose(argv[++i]);
      if (!localization.initial_pose) {
        std::fprintf(stderr,
                     "error: invalid --initial-pose %s: expected four finite "
                     "numbers x,y,z,heading\n",
                     argv[i]);
        return usage(argv[0]);
      }
    } else if (arg == "--log-level") {
      if (i + 1 >= argc) {
        return usage(argv[0]);
      }
      try {
        log_level = mslam::parseLogLevel(argv[++i]);
      } catch (const std::exception &) {
        std::fprintf(stderr, "error: invalid --log-level %s\n", argv[i]);
        return usage(argv[0]);
      }
    } else if (arg == "--threads") {
      if (i + 1 >= argc) {
        return usage(argv[0]);
      }
      const std::string_view value = argv[++i];
      unsigned parsed = 0;
      const auto [end, error] =
          std::from_chars(value.data(), value.data() + value.size(), parsed);
      if (error != std::errc{} || end != value.data() + value.size()) {
        std::fprintf(stderr, "error: invalid --threads %s\n", argv[i]);
        return usage(argv[0]);
      }
      num_threads = parsed;
    } else if (arg.size() > 1 && arg[0] == '-' && arg != "-") {
      // Unknown option (a negative repeat count is not meaningful either).
      return usage(argv[0]);
    } else {
      positional.push_back(argv[i]);
    }
  }
  if (positional.size() < 2 || positional.size() > 3) {
    return usage(argv[0]);
  }
  const char *recording_path = positional[1];
  const int repeats = positional.size() > 2 ? std::atoi(positional[2]) : 3;

  // Open the output first so a bad path fails before a long run.
  std::ofstream map_file;
  if (save_map) {
    map_file.open(save_map_path, std::ios::binary | std::ios::trunc);
    if (!map_file) {
      std::fprintf(stderr, "error: cannot open %s for writing\n",
                   save_map_path.c_str());
      return 1;
    }
  }

  std::ofstream trajectory_file;
  if (save_trajectory) {
    trajectory_file.open(trajectory_path, std::ios::trunc);
    if (!trajectory_file) {
      std::fprintf(stderr, "error: cannot open %s for writing\n",
                   trajectory_path.c_str());
      return 1;
    }
  }

  mslam::JsonConfig json_config(positional[0]);
  try {
    json_config.load();
  } catch (const std::exception &error) {
    std::fprintf(stderr, "error: %s\n", error.what());
    return 1;
  }
  auto config = json_config.getConfig();
  if (imu_fusion.has_value()) {
    config.parameters.imu_fusion = *imu_fusion;
  }
  if (num_threads.has_value()) {
    config.parameters.num_threads = *num_threads;
  }
  if (deskew_translation.has_value()) {
    config.preprocessor.deskew_translation = *deskew_translation;
    try {
      mslam::validateDeskewTranslation(config);
    } catch (const std::exception &error) {
      std::fprintf(stderr, "error: --deskew-translation: %s\n", error.what());
      return 1;
    }
  }
  if (strategy.has_value()) {
    config.strategy = *strategy;
  }
  try {
    mslam::applyLocalizationOverrides(config, localization);
  } catch (const std::exception &error) {
    std::fprintf(stderr, "error: %s\n", error.what());
    return 1;
  }

  // Same: refuse a run that cannot be exported before it starts.
  std::ofstream tum_file;
  if (save_tum) {
    if (const auto refusal = mslam::tumExportRefusal(config)) {
      std::fprintf(stderr, "error: --tum: %s\n", refusal->c_str());
      return 1;
    }
    tum_file.open(tum_path, std::ios::trunc);
    if (!tum_file) {
      std::fprintf(stderr, "error: cannot open %s for writing\n",
                   tum_path.c_str());
      return 1;
    }
  }

  auto logger = spdlog::default_logger();
  logger->set_level(log_level.value_or(spdlog::level::off));

  for (int run = 0; run < repeats; ++run) {
    // A localization start tracks in the frozen fine map of the loaded file
    // (loaded before the timer, per run: the pipeline takes the map).
    std::optional<mslam::LocalizationStart> localization_start;
    std::shared_ptr<mslam::IMap> map;
    if (config.mode == mslam::SlamMode::Localization) {
      localization_start = mslam::loadLocalizationMap(config, *logger).start;
      map = localization_start->map.registrationMap();
    } else {
      auto voxel_map = std::make_shared<mslam::VoxelHashMap>(
          config.map_parameters.resolution,
          config.map_parameters.max_points_per_voxel);
      voxel_map->setNumAdjacentVoxelSearch(config.map_parameters.search_radius);
      map = std::move(voxel_map);
    }
    mslam::Slam slam(logger, config, map);
    BenchOutput output(save_map,
                       mslam::LocalizabilityGates{
                           config.localization.init_min_translation_information,
                           config.localization.init_min_rotation_information});
    mslam::SlamPipeline pipeline(slam, config, logger, output,
                                 std::move(localization_start));
    msensor::ScanPlayer player{std::filesystem::path(recording_path)};

    // Scans wait in file order until the IMU stream has reached their end (or
    // the recording ends), exactly as the live loop holds them.
    std::deque<mslam::Scan> pending;
    // One row per registered scan, buffered per run so that only the last
    // run's rows reach the file.
    std::string trajectory_rows;
    std::size_t next_switch = 0;
    std::size_t processed = 0;
    const auto apply_switches = [&] {
      while (next_switch < switches.size() &&
             switches[next_switch].scan == processed + 1) {
        const ModeSwitch &request = switches[next_switch++];
        const Eigen::Affine3d before = publishedPose(pipeline, slam);
        const mslam::ModeChange change = pipeline.setMode(request.mode);
        const Eigen::Affine3d after = publishedPose(pipeline, slam);
        const Eigen::Affine3d jump = before.inverse() * after;
        const Eigen::AngleAxisd turn(jump.linear());
        std::printf("  switch: scan=%zu to=%s result=%s", request.scan,
                    mslam::toString(request.mode).data(),
                    change.switched()  ? "switched"
                    : change.refused() ? "refused"
                                       : "no-op");
        if (change.refused()) {
          std::printf(" (%s)", change.reason.c_str());
        }
        if (change.switched() &&
            request.mode == mslam::SlamMode::Localization) {
          std::printf(" | frozen map built in %.1f ms: %zu points, %zu voxels",
                      change.build_ms, change.map_points, change.map_voxels);
        }
        std::printf(" | pose jump %.3f mm / %.3f mrad\n",
                    1e3 * jump.translation().norm(),
                    1e3 * std::abs(turn.angle()));
      }
    };
    const auto drain = [&](bool flush) {
      while (!pending.empty() &&
             (flush || pipeline.imuCovers(pending.front()))) {
        apply_switches();
        // The seed scans are inserted at the identity pose, not registered:
        // the state after them is no pose of theirs, so they get no row.
        // In localization the row is the pipeline's call: a scan that was
        // registered and ended in Tracking or Lost.
        const bool seed = pipeline.seeding();
        pipeline.processSyncedScan(pending.front());
        ++processed;
        const bool has_row = pipeline.localizer() != nullptr
                                 ? pipeline.lastScanTracked()
                                 : !seed;
        if (save_trajectory && has_row) {
          appendTrajectoryRow(trajectory_rows, pending.front().header.timestamp,
                              slam);
        }
        pending.pop_front();
      }
    };

    const auto wall_start = Clock::now();
    while (player.next()) {
      const auto &entry = player.getLastEntry();
      if (entry.entry_case() == sensors::RecordingEntry::kImu) {
        pipeline.pushImu(msensor::fromProtobuf(entry.imu()));
        drain(false);
      } else if (entry.entry_case() == sensors::RecordingEntry::kScan) {
        auto scan = msensor::fromProtobuf(entry.scan());
        if (scan.points.empty()) {
          continue;
        }
        pending.push_back(std::move(scan));
        drain(false);
      }
    }
    drain(true);
    pipeline.finish(); // pose graph only: seal the last keyframe, drain
    const double total_ms =
        toMs(std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() -
                                                                  wall_start));

    const auto &timings = pipeline.timings();
    const auto pose = slam.getPose();
    std::printf(
        "run %d scans=%zu total=%.1f ms | preprocess=%.1f register=%.1f "
        "map_insert=%.1f predict=%.1f | pose=[%.9f %.9f %.9f %.9f "
        "%.9f %.9f]\n",
        run, timings.scans, total_ms, toMs(timings.preprocess),
        toMs(timings.update), toMs(timings.map_insert), toMs(timings.predict),
        pose[0], pose[1], pose[2], pose[3], pose[4], pose[5]);
    const auto &stats = slam.registrationStats();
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
    const auto &sync = pipeline.syncStats();
    std::printf("  imu sync: scans=%zu uncovered=%zu splits=%zu "
                "stale_dropped=%zu overflow_dropped=%zu\n",
                sync.scans, sync.scans_uncovered, sync.splits,
                sync.stale_dropped, sync.overflow_dropped);
    std::printf(
        "  scan timing: scans=%zu points per scan min=%zu max=%zu | "
        "gaps n=%zu, header gap minus the previous scan's "
        "points/points_per_second min=%.4f max=%.4f ms, more than "
        "%.1f ms off: %zu\n",
        sync.scans_seen, sync.points_min, sync.points_max, sync.scan_gaps,
        sync.scan_gap_error_min_ms, sync.scan_gap_error_max_ms,
        mslam::ImuScanSynchronizer::kScanGapToleranceMs, sync.scan_gaps_off);
    const auto &prep = pipeline.preprocessStats();
    std::printf("  deskew: translation=%s | scans translated=%zu "
                "rotation_only=%zu without_imu=%zu velocity_clamps=%zu | "
                "points selected=%zu deskewed=%zu\n",
                config.preprocessor.deskew_translation ? "on" : "off",
                prep.scans_translated, prep.scans_rotation_only,
                prep.scans_deskew_without_imu, prep.velocity_clamps,
                prep.points_selected, prep.points_deskewed);
    // The register stage split by registration part; other = what Update()
    // spends outside them (IMU-factor setup, state bookkeeping); the
    // confidence's time is on the confidence line.
    const auto split = slam.registrationTimings();
    const auto split_other = timings.update - split.search - split.normals -
                             split.assembly - split.solve - split.confidence;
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
    {
      const std::size_t updates =
          stats.imu_scans + stats.dead_reckoning_scans + stats.lidar_only_scans;
      std::printf(
          "  confidence: %s | time %.1f ms (%.1f us per scan)\n",
          mslam::formatConfidenceSummary(output.confidenceSummary()).c_str(),
          toMs(split.confidence),
          updates == 0
              ? 0.0
              : 1e3 * toMs(split.confidence) / static_cast<double>(updates));
    }

    if (pipeline.localizer() != nullptr) {
      printLocalization(pipeline, config);
    }
    // Only for a run that localized (a localization start or any --switch), so
    // the stdout of a mapping run stays what it was.
    if (pipeline.localizer() != nullptr || !switches.empty()) {
      printNormalCache(slam.normalCacheStatistics());
    }
    if (!switches.empty()) {
      std::printf("  modes:");
      for (const auto &segment : pipeline.modeSegments()) {
        std::printf(" %s from %s;", mslam::toString(segment.mode).data(),
                    segment.start_ns ? std::to_string(*segment.start_ns).c_str()
                                     : "(no scan)");
      }
      std::printf(" switch time %.1f ms\n",
                  toMs(pipeline.timings().mode_switch));
    }

    if (const auto graph = pipeline.backendResult()) {
      printPoseGraph(*graph, pipeline, slam, timings,
                     config.pose_graph.mini_map_voxel_size);
    }

    if (save_tum && run == repeats - 1) {
      const auto graph = pipeline.backendResult();
      const auto rows =
          mslam::resolveTrajectory(pipeline.scanRecords(), graph.get());
      try {
        mslam::writeTumTrajectory(
            tum_file, mslam::describeTumExport(config, positional[0], pipeline),
            rows);
        tum_file.close();
      } catch (const std::exception &error) {
        std::fprintf(stderr, "error: writing %s: %s\n", tum_path.c_str(),
                     error.what());
        return 1;
      }
      if (!tum_file) {
        std::fprintf(stderr, "error: writing %s failed\n", tum_path.c_str());
        return 1;
      }
      std::printf("tum: %s rows=%zu\n", tum_path.c_str(), rows.size());
      if (graph) {
        printSeams(pipeline.scanRecords(), rows);
      }
    }

    if (save_trajectory && run == repeats - 1) {
      trajectory_file << k_trajectory_header << trajectory_rows;
      trajectory_file.close();
      if (!trajectory_file) {
        std::fprintf(stderr, "error: writing %s failed\n",
                     trajectory_path.c_str());
        return 1;
      }
      std::printf("trajectory: %s rows=%zu\n", trajectory_path.c_str(),
                  static_cast<std::size_t>(std::count(
                      trajectory_rows.begin(), trajectory_rows.end(), '\n')));
    }

    if (save_map && run == repeats - 1) {
      std::size_t points = 0;
      for (const auto &chunk : output.chunks()) {
        points += chunk.size();
      }
      try {
        const auto bytes = mslam::writePlyPointCloud(
            map_file, output.chunks(),
            mslam::mapProvenanceComments(config, recording_path,
                                         positional[0]));
        map_file.close();
        std::printf("map: %s points=%zu size=%ju bytes\n",
                    save_map_path.c_str(), points,
                    static_cast<std::uintmax_t>(bytes));
      } catch (const std::exception &error) {
        std::fprintf(stderr, "error: writing %s: %s\n", save_map_path.c_str(),
                     error.what());
        return 1;
      }
    }
  }
  return 0;
}

int main(int argc, char **argv) {
  // An error the map loader or the pipeline raises is printed like the other
  // errors instead of aborting.
  try {
    return runBench(argc, argv);
  } catch (const std::exception &error) {
    std::fprintf(stderr, "error: %s\n", error.what());
    return 1;
  }
}
