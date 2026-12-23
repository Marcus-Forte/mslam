#pragma once

#include <array>
#include <optional>
#include <ostream>
#include <spdlog/logger.h>
#include <stdexcept>
#include <string>
#include <string_view>

namespace mslam {

enum class MapType { Voxel };
enum class RegistrationMetric3D { PointToPoint, PointToPlane };
enum class DownsampleFilter { VoxelGrid, VoxelHash };
/// How the IMU enters the estimate when `with_imu` is on.
/// PreintegrationFactor: the IMU is a residual of the joint optimization
/// (pose, velocity, biases). DeadReckoning: the IMU is only integrated forward
/// and that pose seeds a pose-only scan registration.
enum class ImuFusion { PreintegrationFactor, DeadReckoning };
/// Which estimator runs. Odometry: LiDAR-inertial odometry only (default).
/// PoseGraph: the same odometry plus a keyframe pose-graph back end with loop
/// closure; see `PoseGraphParameters`.
enum class SlamStrategy { Odometry, PoseGraph };
/// What the run does with the map. Mapping: the map is built from the scans
/// (with the strategy above). Localization: a given map is frozen and every
/// scan is only registered against it; the pose is in that map's frame. The
/// config's `slam.mode` is the START mode; it is not a third strategy so that
/// a later runtime switch can go either way and keep `SlamStrategy` as the
/// mapping strategy (docs/localization_history.md).
enum class SlamMode { Mapping, Localization };

inline constexpr std::string_view toString(spdlog::level::level_enum level) {
  switch (level) {
  case spdlog::level::trace:
    return "TRACE";
  case spdlog::level::debug:
    return "DEBUG";
  case spdlog::level::info:
    return "INFO";
  case spdlog::level::warn:
    return "WARNING";
  case spdlog::level::err:
    return "ERROR";
  }

  throw std::runtime_error("Invalid log level");
}

/// Parses the `log_level` strings of the JSON configurations.
/// \throws std::runtime_error for any other string.
inline spdlog::level::level_enum parseLogLevel(const std::string &log_level) {
  if (log_level == "trace") {
    return spdlog::level::trace;
  }
  if (log_level == "debug") {
    return spdlog::level::debug;
  }
  if (log_level == "info") {
    return spdlog::level::info;
  }
  if (log_level == "warning") {
    return spdlog::level::warn;
  }
  if (log_level == "error") {
    return spdlog::level::err;
  }

  throw std::runtime_error("Invalid log_level field: " + log_level);
}

inline constexpr std::string_view toString(RegistrationMetric3D metric) {
  switch (metric) {
  case RegistrationMetric3D::PointToPoint:
    return "point_to_point";
  case RegistrationMetric3D::PointToPlane:
    return "point_to_plane";
  }

  throw std::runtime_error("Invalid 3D registration metric");
}

inline constexpr std::string_view toString(DownsampleFilter filter) {
  switch (filter) {
  case DownsampleFilter::VoxelGrid:
    return "voxel_grid";
  case DownsampleFilter::VoxelHash:
    return "voxel_hash";
  }

  throw std::runtime_error("Invalid downsample filter");
}

inline constexpr std::string_view toString(ImuFusion fusion) {
  switch (fusion) {
  case ImuFusion::PreintegrationFactor:
    return "preintegration_factor";
  case ImuFusion::DeadReckoning:
    return "dead_reckoning";
  }

  throw std::runtime_error("Invalid IMU fusion");
}

inline constexpr std::string_view toString(SlamStrategy strategy) {
  switch (strategy) {
  case SlamStrategy::Odometry:
    return "odometry";
  case SlamStrategy::PoseGraph:
    return "pose_graph";
  }

  throw std::runtime_error("Invalid SLAM strategy");
}

inline constexpr std::string_view toString(SlamMode mode) {
  switch (mode) {
  case SlamMode::Mapping:
    return "mapping";
  case SlamMode::Localization:
    return "localization";
  }

  throw std::runtime_error("Invalid SLAM mode");
}

/// The inverse of toString(SlamStrategy): nullopt for any other text. Shared by
/// the JSON config and the command lines, so they accept the same spellings.
inline std::optional<SlamStrategy> parseSlamStrategy(std::string_view text) {
  if (text == toString(SlamStrategy::Odometry)) {
    return SlamStrategy::Odometry;
  }
  if (text == toString(SlamStrategy::PoseGraph)) {
    return SlamStrategy::PoseGraph;
  }
  return std::nullopt;
}

/// The inverse of toString(SlamMode): nullopt for any other text.
inline std::optional<SlamMode> parseSlamMode(std::string_view text) {
  if (text == toString(SlamMode::Mapping)) {
    return SlamMode::Mapping;
  }
  if (text == toString(SlamMode::Localization)) {
    return SlamMode::Localization;
  }
  return std::nullopt;
}

/**
 * @brief Algorithm Paramters.
 *
 */
struct SlamParameters {
  unsigned int opt_iterations = 5;
  unsigned int reg_iterations = 5;
  float max_correspondence_distance = 0.1;
  ImuFusion imu_fusion = ImuFusion::PreintegrationFactor; // only with_imu
  // Threads for the correspondence search and normal estimation: 1 runs
  // sequentially, 0 uses every hardware thread. Results do not depend on it.
  unsigned int num_threads = 1;
};

/**
 * @brief Pose-graph back end (only used when `strategy` is PoseGraph).
 *
 * The msensor driver already accumulates each scan, so a scan is dense enough
 * and there is no minimum scan count: a keyframe's mini map is built from the
 * scans between it and the next keyframe.
 */
struct PoseGraphParameters {
  // --- Keyframes ---
  // A scan opens a new keyframe when it moved this far from the current one.
  // 0.5 m / 15 deg keeps mini maps compact while consecutive keyframes still
  // overlap strongly (needed by the loop verification).
  double keyframe_distance = 0.5; // m
  double keyframe_angle = 0.26;   // rad (about 15 deg)
  // Close a keyframe after this long even when standing still, bounding the
  // mini map (and the wait for a loop check). 0 = off.
  double keyframe_max_interval_s = 0.0; // s
  // Thinning of a mini map, and the voxel a keyframe owns. Not a config key:
  // JsonConfig sets it to map.resolution, so the published map and the
  // registration map share one voxel size. The default is for code that builds
  // the parameters directly (tests).
  double mini_map_voxel_size = 0.05; // m
  // Points a keyframe keeps per voxel it owns (the published map). Not a config
  // key: JsonConfig sets it to map.max_points_per_voxel. 1 keeps a running
  // centroid per voxel (the default for code that builds the parameters).
  unsigned int max_points_per_voxel = 1;

  // --- Loop closure ---
  // Candidates: keyframes within this distance (map frame) of the new one.
  // Chosen a few times the expected drift over a loop, but small enough to
  // keep scans overlapping.
  double loop_search_radius = 2.0; // m
  // Skip candidates younger than this many keyframes, so neighbours along the
  // trajectory are not mistaken for revisits (10 keyframes = about 5 m).
  unsigned int loop_min_separation = 10; // keyframes
  // The verification target is the candidate plus this many keyframes on each
  // side (a denser, less noisy target than one mini map).
  unsigned int loop_submap_keyframes = 2;
  // Verification gates, the two figures register_scans reports. 0.05 m is
  // about twice the map noise (21 mm RMS measured), 60 % rejects partial or
  // wrong overlaps.
  double loop_max_rms = 0.05;             // m
  double loop_min_matched_fraction = 0.6; // (0, 1]
  // 1-sigma of a loop edge; a verified ICP result is tighter than odometry.
  double loop_sigma_translation = 0.02; // m
  double loop_sigma_rotation = 0.005;   // rad

  // --- Odometry edges ---
  // 1-sigma of the relative pose between consecutive keyframes. Larger than a
  // loop edge so a closure pulls the chain, but not so loose that the graph
  // ignores the odometry.
  double odometry_sigma_translation = 0.05; // m
  double odometry_sigma_rotation = 0.01;    // rad

  // --- Optimizer ---
  unsigned int optimizer_iterations = 20; // Levenberg-Marquardt iterations
  // true: run the back end inline on the SLAM thread so a replay does not
  // depend on timing (bench_slam, integration test); false: worker thread.
  bool synchronous = false;
};

/// Where the sensor is in the map's frame at the start of a localization: a
/// position and the heading, the direction of the sensor's x axis in the map's
/// horizontal plane (`atan2(R(1,0), R(0,0))`). Roll and pitch come from the
/// accelerometer, so they are not part of the hint.
struct InitialPose {
  double x = 0.0;       // m
  double y = 0.0;       // m
  double z = 0.0;       // m
  double heading = 0.0; // rad
};

/// What the caller knows about where the sensor is: the hint of the config
/// (`localization.initial_pose`) or of a SetPose request, and the window of the
/// search around it.
struct AlignmentHint {
  InitialPose pose;            ///< x, y, z (m) and heading (rad), map frame
  double position_sigma = 0.0; ///< m, >= 0
  double heading_sigma = 0.0;  ///< rad, >= 0; pi or more is a full sweep
};

/**
 * @brief Localization against a frozen map (`slam.mode` localization; the
 * block is parsed and validated in every mode).
 *
 * The defaults were set from the Step 0b measurements
 * (docs/localization_history.md, "Step 0b result"): cross-session pairs of the
 * recordings in test/data and the simulator, a grid of hint errors, no ground
 * truth for the real pairs. The sigmas follow the Step 0a probe, where a prior
 * up to 0.5 m and 15 deg always converged. Marked (0b) below: set by that step;
 * "provisional": a first value to revisit in Step 4e, when the Localizer runs
 * on the live pipeline.
 */
struct LocalizationParameters {
  /// PLY file of the map, in the frame of the mapping session that made it.
  /// A relative path in a config file is relative to that file's directory;
  /// JsonConfig resolves it. Empty: none (only valid for a mapping start).
  std::string map;
  InitialPose initial_pose;
  // The hint's search window: how far the sensor may be from `initial_pose`.
  double initial_position_sigma = 0.5; // m
  double initial_heading_sigma = 0.26; // rad (about 15 deg)

  // --- Initial alignment ---
  unsigned int init_scans = 10;   // scans in the (still) window
  unsigned int init_attempts = 3; // windows tried before waiting for a pose
  // Gates of the best result (0b). Every correct result of the grid (1.4 to
  // 11.8 mm RMS, 99.1 to 99.9 % matched, at least 24300 matches) and every
  // wrong one (37.8 mm and more on the recordings; on the simulator's
  // symmetric rooms a half-turned fit at 14 mm and 91 % matched) are on
  // opposite sides of 20 mm and 95 %. init_min_matches is a floor against a
  // tiny window, not a discriminator.
  unsigned int init_min_matches = 1000;
  double init_min_matched_fraction = 0.95; // [0, 1] (0b)
  double init_max_rms = 0.02;              // m (0b)

  // --- Initial alignment search (InitialAligner). (0a): the settings of the
  // Step 0a probe; (0b): confirmed or changed by Step 0b. ---
  // The coarse map: a second voxel map of the frozen map's points, at this
  // voxel size with this many points per voxel (first N in file order). 0.5 m
  // found the same poses as 0.25 m on the whole grid, 2.3 times faster; 0.1 m
  // was 5 times slower and no better (0b).
  double init_coarse_resolution = 0.5;               // m (0b)
  unsigned int init_coarse_max_points_per_voxel = 8; // (0a)
  // Coarse ICP gate; the coarse map's search radius is
  // ceil(gate / resolution) voxels, clamped to 1..8.
  double init_coarse_gate = 1.0; // m (0a)
  // Window thinning (VoxelGrid centroids): the coarse stage and the scoring,
  // and the fine stage.
  double init_coarse_voxel = 0.1;             // m
  double init_fine_gate = 0.3;                // m, fine ICP gate and fit gate
  double init_fine_voxel = 0.05;              // m (0a), <= init_coarse_voxel
  unsigned int init_reg_iterations = 30;      // ICP rounds per stage (0a)
  unsigned int init_optimizer_iterations = 5; // per round (0a)
  // Candidate grid: headings from initial_heading_sigma, positions from
  // initial_position_sigma.
  // (0b) 30 deg. With 0.5 m coarse voxels a 60 deg step lost no run of 189 on
  // the wide window, 45 deg lost 1 (a hint 60 deg off, between its candidates),
  // 90 deg lost 28: the margin of 30 deg is kept. 0.5 m steps found nothing
  // more than 1 m.
  double init_heading_step = 0.5236;      // rad, 30 deg
  double init_position_step = 1.0;        // m
  unsigned int init_max_candidates = 100; // more: the search is refused
  // (0b) 3 distinct coarse results: with 2 the correct one was missed in 6 of
  // 189 runs (2 m hints), with 1 there is no runner-up for the uniqueness test
  // and the half-turned fit above was accepted by the gates of that day.
  unsigned int init_refine_candidates = 3; // distinct coarse results wanted
  unsigned int init_max_refinements = 6;   // coarse ICPs at most
  // Two results are distinct beyond this distance or this rotation angle.
  double init_separation_distance = 0.25; // m
  double init_separation_angle = 0.1745;  // rad, 10 deg
  // The runner-up's RMS must exceed this times the best RMS. The correct
  // results that had a runner-up measured 2.9 to 10.1 times (0b); no wrong
  // result ever reached this test (the RMS or matched gates stopped it), so
  // 1.5 is a margin, not a measured edge.
  double init_uniqueness_ratio = 1.5; // >= 1
  // Degeneracy of the best result: smallest eigenvalue of the translation /
  // rotation block of the point-to-plane information, per matched point
  // (InitialAligner.hh). The defaults sit between a synthetic corridor (0.0036,
  // 0.49 m^2) and the recordings (0.19 to 0.24, 1.7 to 1.8 m^2), Step 4b;
  // the grid of Step 0b found 0.225 and 1.26 as the smallest of a correct
  // result and no degenerate scene (0b: unchanged, no degenerate real scene).
  double init_min_translation_information = 0.03; // dimensionless, <= 1/3
  double init_min_rotation_information = 0.1;     // m^2

  // --- Stillness of the init window ---
  double still_max_gyro = 0.05; // rad/s, norm of the gyro
  // m/s^2: distance of the scaled specific force's norm from g.
  double still_max_accel_deviation = 0.5;
  // This many contiguous samples above a threshold count as motion.
  unsigned int still_motion_samples = 5;

  // --- Lost and recovery (consecutive scans, on Slam::lastFit()). Provisional
  // (0b), revisit in Step 4e: the per-scan fit of the mapping runs of five
  // recordings had final RMS up to 33 mm (99.9th percentile 31 mm) and matched
  // fractions down to 0.75 (0.1th percentile 0.79), so 0.08 m / 0.5 sit at 2.4
  // and 1.5 times the worst scan and the recovery gates (0.05 m / 0.7) above
  // the worst tracked scan. Not measured: real losses, which need Step 4e. ---
  double lost_min_matched_fraction = 0.5; // [0, 1]
  double lost_max_rms = 0.08;             // m
  unsigned int lost_scans = 5;
  double recover_min_matched_fraction = 0.7; // [0, 1], >= the lost one
  double recover_max_rms = 0.05;             // m, <= the lost one
  unsigned int recover_scans = 5;
  double lost_timeout_s = 10.0; // s lost before waiting for a pose
};

/**
 * @brief sensor data preprocessor
 *
 */
struct PreProcessor {
  float voxel_size = 0.1F;             // input scan voxel downsampling
  float min_distance_to_center = 0.0F; // remove points closer than this
  float min_intensity = 0.0F; // reject points with intensity below this
  DownsampleFilter downsample_filter = DownsampleFilter::VoxelGrid;
  // Point rate (pts/s): point i of a scan was taken i / points_per_second after
  // the first. 0 means no per-point timing: no deskew, no scan end for the IMU
  // sync (scans take what has arrived) and the first point's time stamps the
  // scan.
  unsigned int points_per_second = 0;
  // on/off: remove the rotation of the sensor over the scan, integrating the
  // IMU's gyro (needs imu and points_per_second). The points end up in the
  // sensor frame at the scan's last point.
  bool deskew = false;
  // on/off, needs deskew, points_per_second and imu: also remove the
  // translation, with the velocity the IMU prediction has at the scan end and
  // the gyro bias subtracted (SlamPipeline). Off: rotation only, so the
  // translation of a pose lags its rotation by about half a scan.
  // Default of a CONFIG FILE (JsonConfig): when the key is absent it is on
  // exactly when deskew, points_per_second > 0 and imu allow it. The default
  // of this struct stays false, so a configuration built in code (the unit
  // tests) keeps the rotation-only path unless it sets the field.
  bool deskew_translation = false;
};

/**
 * @brief MAP Parameters
 *
 */
struct MapParameters {
  float resolution = 0.2;
  unsigned int max_points_per_voxel = 5;
  // Bound on the registration map so per-scan cost does not grow with the
  // session. 0 disables the corresponding bound.
  float max_range = 0.0F; // drop voxels farther than this from the pose
  unsigned int max_voxels = 300000; // hard voxel budget, evict farthest
  // Neighbourhood searched around a query's voxel, in voxels (0 = the query's
  // voxel only, 1 = 3x3x3, n = (2n+1)^3). The nearest neighbour is only
  // guaranteed within search_radius * resolution.
  int search_radius = 1;
  /// Largest accepted search_radius (= VoxelHashMap::kMaxAdjacentVoxels).
  static constexpr int kMaxSearchRadius = 8;
};

/**
 * @brief Pose of the IMU in the LiDAR (sensor) frame: a vector v in IMU axes is
 * R v in LiDAR axes, with R = Rx(roll) * Ry(pitch) * Rz(yaw) (mslam's Euler
 * convention), and the IMU's origin is at `translation` in the LiDAR frame.
 * Config key `imu_extrinsic` (optional; absent means the IMU frame is the LiDAR
 * frame, as before). The Livox Mid-360 user manual gives translation
 * (0.011, 0.02329, -0.04412) m and no rotation.
 */
struct ImuExtrinsic {
  std::array<double, 3> translation{0.0, 0.0, 0.0}; // m
  std::array<double, 3> rotation{0.0, 0.0, 0.0};    // roll, pitch, yaw (rad)

  friend std::ostream &operator<<(std::ostream &os,
                                  const ImuExtrinsic &extrinsic) {
    const auto &t = extrinsic.translation;
    const auto &r = extrinsic.rotation;
    return os << "translation [" << t[0] << " " << t[1] << " " << t[2]
              << "] m, rotation [" << r[0] << " " << r[1] << " " << r[2]
              << "] rad";
  }
};

/**
 * @brief SLAM Configuraton.
 *
 */
struct SlamConfiguration {
  bool with_imu = false;
  bool with_lidar = true;
  // Relay the remote sensor server's camera to viewers (CameraRelay). The SLAM
  // does not use the images.
  bool with_camera = false;
  double imu_acceleration_scale = 1.0;
  // Absent: the IMU frame is the LiDAR frame. Set: every IMU sample is
  // converted to the LiDAR frame on arrival (ImuToLidar,
  // SlamPipeline::pushImu).
  std::optional<ImuExtrinsic> imu_extrinsic;
  spdlog::level::level_enum log_level = spdlog::level::info;
  MapType map_type = MapType::Voxel;
  std::string remote_scanner = "local";

  PreProcessor preprocessor;
  SlamParameters parameters;
  MapParameters map_parameters;
  SlamStrategy strategy = SlamStrategy::Odometry;
  PoseGraphParameters pose_graph;      // used when strategy == PoseGraph
  SlamMode mode = SlamMode::Mapping;   // the start mode
  LocalizationParameters localization; // used when mode == Localization

  friend std::ostream &operator<<(std::ostream &os, SlamConfiguration config) {
    os << "IMU: " << config.with_imu << "\n"
       << "LIDAR: " << config.with_lidar << "\n"
       << "Camera: " << config.with_camera << "\n"
       << "IMU Acceleration Scale: " << config.imu_acceleration_scale << "\n";
    if (config.imu_extrinsic) {
      os << "IMU Extrinsic: " << *config.imu_extrinsic << "\n";
    } else {
      os << "IMU Extrinsic: none (IMU frame = LiDAR frame)\n";
    }
    os << "Log Level: " << toString(config.log_level) << "\n"
       << "Scanner: " << config.remote_scanner << "\n"
       << "# MAP Parameters #" << "\n"
       << "Map Type: " << "VoxelHash" << "\n"
       << "Map resolution: " << config.map_parameters.resolution << "\n"
       << "Max pts per voxel: " << config.map_parameters.max_points_per_voxel
       << "\n"
       << "Max map range: " << config.map_parameters.max_range << "\n"
       << "Max map voxels: " << config.map_parameters.max_voxels << "\n"
       << "Map search radius: " << config.map_parameters.search_radius
       << " voxels\n"
       << "# Preprocessor Parameters #" << "\n"
       << "Voxel Size: " << config.preprocessor.voxel_size << "\n"
       << "Min Distance To Center: "
       << config.preprocessor.min_distance_to_center << "\n"
       << "Downsample Filter: "
       << toString(config.preprocessor.downsample_filter) << "\n"
       << "# SLAM Parameters #" << "\n"
       << "Optimizer Iterations: " << config.parameters.opt_iterations << "\n"
       << "Registration Iterations: " << config.parameters.reg_iterations
       << "\n"
       << "Max Corr. Distance: "
       << config.parameters.max_correspondence_distance << "\n"
       << "IMU Fusion: " << toString(config.parameters.imu_fusion) << "\n"
       << "Threads: " << config.parameters.num_threads << "\n"
       << "Strategy: " << toString(config.strategy) << "\n"
       << "Mode: " << toString(config.mode) << "\n";
    if (config.mode == SlamMode::Localization) {
      const auto &loc = config.localization;
      os << "# Localization Parameters #" << "\n"
         << "Map: " << loc.map << "\n"
         << "Initial pose: [" << loc.initial_pose.x << " " << loc.initial_pose.y
         << " " << loc.initial_pose.z << " " << loc.initial_pose.heading
         << "] (x y z heading)\n"
         << "Initial position sigma: " << loc.initial_position_sigma << "\n"
         << "Initial heading sigma: " << loc.initial_heading_sigma << "\n";
    }
    if (config.strategy == SlamStrategy::PoseGraph) {
      const auto &pg = config.pose_graph;
      os << "# Pose Graph Parameters #" << "\n"
         << "Keyframe distance: " << pg.keyframe_distance << "\n"
         << "Keyframe angle: " << pg.keyframe_angle << "\n"
         << "Keyframe max interval: " << pg.keyframe_max_interval_s << "\n"
         << "Mini map voxel size: " << pg.mini_map_voxel_size << "\n"
         << "Mini map max points per voxel: " << pg.max_points_per_voxel << "\n"
         << "Loop search radius: " << pg.loop_search_radius << "\n"
         << "Loop min separation: " << pg.loop_min_separation << "\n"
         << "Loop submap keyframes: " << pg.loop_submap_keyframes << "\n"
         << "Loop max RMS: " << pg.loop_max_rms << "\n"
         << "Loop min matched fraction: " << pg.loop_min_matched_fraction
         << "\n"
         << "Loop sigma translation: " << pg.loop_sigma_translation << "\n"
         << "Loop sigma rotation: " << pg.loop_sigma_rotation << "\n"
         << "Odometry sigma translation: " << pg.odometry_sigma_translation
         << "\n"
         << "Odometry sigma rotation: " << pg.odometry_sigma_rotation << "\n"
         << "Pose graph optimizer iterations: " << pg.optimizer_iterations
         << "\n"
         << "Pose graph synchronous: " << pg.synchronous << "\n";
    }
    return os;
  }
};

class IConfig {
public:
  virtual void load() = 0;
  inline SlamConfiguration getConfig() const { return config_; }

protected:
  SlamConfiguration config_;
};

} // namespace mslam