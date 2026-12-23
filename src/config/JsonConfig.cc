#include "mslam/config/JsonConfig.hh"

#include "jsoncpp/json/reader.h"
#include "mslam/config/Validation.hh"
#include <array>
#include <charconv>
#include <cstdlib>

#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>

namespace mslam {

namespace {
// Upper bound of slam.num_threads, only to reject nonsense.
constexpr unsigned kMaxThreads = 256;

mslam::DownsampleFilter parseDownsampleFilter(const std::string &filter) {
  if (filter == "voxel_grid") {
    return mslam::DownsampleFilter::VoxelGrid;
  }
  if (filter == "voxel_hash" || filter == "voxel_first_point") {
    return mslam::DownsampleFilter::VoxelHash;
  }

  throw std::runtime_error("Invalid preprocessor downsample_filter: " + filter);
}

mslam::ImuFusion parseImuFusion(const std::string &fusion) {
  if (fusion == "preintegration_factor") {
    return mslam::ImuFusion::PreintegrationFactor;
  }
  if (fusion == "dead_reckoning") {
    return mslam::ImuFusion::DeadReckoning;
  }

  throw std::runtime_error("Invalid slam imu_fusion: " + fusion);
}

mslam::SlamStrategy parseSlamStrategyKey(const std::string &strategy) {
  if (const auto parsed = mslam::parseSlamStrategy(strategy)) {
    return *parsed;
  }

  throw std::runtime_error("Invalid slam strategy: " + strategy);
}

mslam::SlamMode parseSlamModeKey(const std::string &mode) {
  if (const auto parsed = mslam::parseSlamMode(mode)) {
    return *parsed;
  }

  throw std::runtime_error("Invalid slam mode: " + mode +
                           " (expected \"mapping\" or \"localization\")");
}

// Optional numeric key of the `section` block: leaves `value` untouched when
// absent, throws unless the key is a number in (min, max] (or [min, max] when
// `min_inclusive`).
void readNumber(const char *section, const Json::Value &block, const char *key,
                double &value, double min, double max, bool min_inclusive) {
  const auto &node = block[key];
  if (node.isNull()) {
    return;
  }
  const double v = node.isNumeric() ? node.asDouble() : std::nan("");
  if (!std::isfinite(v) || v > max || (min_inclusive ? v < min : v <= min)) {
    throw std::runtime_error(std::string("Invalid ") + section + " " + key +
                             " setting");
  }
  value = v;
}

void readCount(const char *section, const Json::Value &block, const char *key,
               unsigned int &value, unsigned int min, unsigned int max) {
  const auto &node = block[key];
  if (node.isNull()) {
    return;
  }
  // Only a JSON integer token is a count (jsoncpp's isIntegral accepts 2.0).
  const bool is_integer_token =
      node.type() == Json::intValue || node.type() == Json::uintValue;
  if (!is_integer_token || node.asDouble() < min || node.asDouble() > max) {
    throw std::runtime_error(std::string("Invalid ") + section + " " + key +
                             " setting: expected an integer in [" +
                             std::to_string(min) + ", " + std::to_string(max) +
                             "]");
  }
  value = node.asUInt();
}

// Largest accepted |component| of imu_extrinsic.translation (m): far above any
// sensor head, and it catches a translation written in millimetres.
constexpr double kMaxExtrinsicTranslation = 10.0;

// `key` of the imu_extrinsic block: absent leaves `value` untouched, otherwise
// an array of three finite numbers, each within `limit` in magnitude.
void readExtrinsicTriple(const Json::Value &block, const char *key,
                         std::array<double, 3> &value, double limit,
                         const char *expected) {
  const auto &node = block[key];
  if (node.isNull()) {
    return;
  }
  bool valid = node.isArray() && node.size() == 3;
  for (Json::ArrayIndex i = 0; valid && i < 3; ++i) {
    valid = node[i].isNumeric() && std::isfinite(node[i].asDouble()) &&
            std::abs(node[i].asDouble()) <= limit;
  }
  if (!valid) {
    throw std::runtime_error(std::string("Invalid imu_extrinsic ") + key +
                             " setting: expected " + expected);
  }
  for (Json::ArrayIndex i = 0; i < 3; ++i) {
    value[i] = node[i].asDouble();
  }
}

std::optional<ImuExtrinsic> parseImuExtrinsic(const Json::Value &block) {
  if (block.isNull()) {
    return std::nullopt;
  }
  if (!block.isObject()) {
    throw std::runtime_error(
        "Invalid imu_extrinsic setting: expected an object with translation "
        "and rotation");
  }
  rejectUnknownKeys(block, "imu_extrinsic", {"translation", "rotation"},
                    "config");
  ImuExtrinsic extrinsic;
  readExtrinsicTriple(block, "translation", extrinsic.translation,
                      kMaxExtrinsicTranslation,
                      "an array of 3 finite numbers [x, y, z], the IMU's "
                      "position in the LiDAR frame in metres (each at most "
                      "10 m)");
  readExtrinsicTriple(block, "rotation", extrinsic.rotation,
                      std::numeric_limits<double>::max(),
                      "an array of 3 finite numbers [roll, pitch, yaw] in "
                      "radians (R = Rx * Ry * Rz)");
  return extrinsic;
}

PoseGraphParameters parsePoseGraph(const Json::Value &block) {
  PoseGraphParameters pg;
  if (block.isNull()) {
    return pg;
  }
  if (!block.isObject()) {
    throw std::runtime_error("Invalid pose_graph setting: expected an object");
  }
  rejectUnknownKeys(
      block, "pose_graph",
      {"keyframe_distance", "keyframe_angle", "keyframe_max_interval_s",
       "loop_search_radius", "loop_min_separation", "loop_submap_keyframes",
       "loop_max_rms", "loop_min_matched_fraction", "loop_sigma_translation",
       "loop_sigma_rotation", "odometry_sigma_translation",
       "odometry_sigma_rotation", "optimizer_iterations", "synchronous"},
      "config");
  constexpr double kInf = std::numeric_limits<double>::infinity();
  constexpr double kPi = 3.14159265358979323846;
  readNumber("pose_graph", block, "keyframe_distance", pg.keyframe_distance,
             0.0, kInf, false);
  readNumber("pose_graph", block, "keyframe_angle", pg.keyframe_angle, 0.0, kPi,
             false);
  readNumber("pose_graph", block, "keyframe_max_interval_s",
             pg.keyframe_max_interval_s, 0.0, kInf, true);
  readNumber("pose_graph", block, "loop_search_radius", pg.loop_search_radius,
             0.0, kInf, false);
  readCount("pose_graph", block, "loop_min_separation", pg.loop_min_separation,
            1, 1000000);
  readCount("pose_graph", block, "loop_submap_keyframes",
            pg.loop_submap_keyframes, 0, 1000);
  readNumber("pose_graph", block, "loop_max_rms", pg.loop_max_rms, 0.0, kInf,
             false);
  readNumber("pose_graph", block, "loop_min_matched_fraction",
             pg.loop_min_matched_fraction, 0.0, 1.0, false);
  readNumber("pose_graph", block, "loop_sigma_translation",
             pg.loop_sigma_translation, 0.0, kInf, false);
  readNumber("pose_graph", block, "loop_sigma_rotation", pg.loop_sigma_rotation,
             0.0, kInf, false);
  readNumber("pose_graph", block, "odometry_sigma_translation",
             pg.odometry_sigma_translation, 0.0, kInf, false);
  readNumber("pose_graph", block, "odometry_sigma_rotation",
             pg.odometry_sigma_rotation, 0.0, kInf, false);
  readCount("pose_graph", block, "optimizer_iterations",
            pg.optimizer_iterations, 1, 10000);
  if (!block["synchronous"].isNull()) {
    if (!block["synchronous"].isBool()) {
      throw std::runtime_error(
          "Invalid pose_graph synchronous setting: expected on/off");
    }
    pg.synchronous = block["synchronous"].asBool();
  }
  return pg;
}

// Finite number or non-negative integer of the localization block; the ranges
// are checked by validateLocalization(), which also runs after the
// command-line overrides.
void readLocalizationNumber(const Json::Value &block, const char *key,
                            double &value) {
  constexpr double kInf = std::numeric_limits<double>::infinity();
  readNumber("localization", block, key, value, -kInf, kInf, true);
}

void readLocalizationCount(const Json::Value &block, const char *key,
                           unsigned int &value) {
  readCount("localization", block, key, value, 0, 1000000000);
}

// `config_dir` is the directory of the config file: a relative `map` is
// relative to it, not to the working directory.
LocalizationParameters
parseLocalization(const Json::Value &block,
                  const std::filesystem::path &config_dir) {
  LocalizationParameters loc;
  if (block.isNull()) {
    return loc;
  }
  if (!block.isObject()) {
    throw std::runtime_error(
        "Invalid localization setting: expected an object");
  }
  rejectUnknownKeys(block, "localization",
                    {"map",
                     "initial_pose",
                     "initial_position_sigma",
                     "initial_heading_sigma",
                     "init_scans",
                     "init_attempts",
                     "init_min_matches",
                     "init_min_matched_fraction",
                     "init_max_rms",
                     "init_coarse_resolution",
                     "init_coarse_max_points_per_voxel",
                     "init_coarse_gate",
                     "init_coarse_voxel",
                     "init_fine_gate",
                     "init_fine_voxel",
                     "init_reg_iterations",
                     "init_optimizer_iterations",
                     "init_heading_step",
                     "init_position_step",
                     "init_max_candidates",
                     "init_refine_candidates",
                     "init_max_refinements",
                     "init_separation_distance",
                     "init_separation_angle",
                     "init_uniqueness_ratio",
                     "init_min_translation_information",
                     "init_min_rotation_information",
                     "still_max_gyro",
                     "still_max_accel_deviation",
                     "still_motion_samples",
                     "lost_min_matched_fraction",
                     "lost_max_rms",
                     "lost_scans",
                     "recover_min_matched_fraction",
                     "recover_max_rms",
                     "recover_scans",
                     "lost_timeout_s"},
                    "config");

  if (!block["map"].isNull()) {
    if (!block["map"].isString()) {
      throw std::runtime_error(
          "Invalid localization map setting: expected a path string");
    }
    std::filesystem::path map = block["map"].asString();
    if (!map.empty() && map.is_relative()) {
      map = config_dir / map;
    }
    loc.map = map.string();
  }

  if (!block["initial_pose"].isNull()) {
    const auto &pose = block["initial_pose"];
    bool valid = pose.isArray() && pose.size() == 4;
    for (Json::ArrayIndex i = 0; valid && i < pose.size(); ++i) {
      valid = pose[i].isNumeric() && std::isfinite(pose[i].asDouble());
    }
    if (!valid) {
      throw std::runtime_error(
          "Invalid localization initial_pose setting: expected an array of "
          "4 finite numbers [x, y, z, heading] (m, rad)");
    }
    loc.initial_pose = {.x = pose[0].asDouble(),
                        .y = pose[1].asDouble(),
                        .z = pose[2].asDouble(),
                        .heading = pose[3].asDouble()};
  }

  readLocalizationNumber(block, "initial_position_sigma",
                         loc.initial_position_sigma);
  readLocalizationNumber(block, "initial_heading_sigma",
                         loc.initial_heading_sigma);
  readLocalizationCount(block, "init_scans", loc.init_scans);
  readLocalizationCount(block, "init_attempts", loc.init_attempts);
  readLocalizationCount(block, "init_min_matches", loc.init_min_matches);
  readLocalizationNumber(block, "init_min_matched_fraction",
                         loc.init_min_matched_fraction);
  readLocalizationNumber(block, "init_max_rms", loc.init_max_rms);
  readLocalizationNumber(block, "init_coarse_resolution",
                         loc.init_coarse_resolution);
  readLocalizationCount(block, "init_coarse_max_points_per_voxel",
                        loc.init_coarse_max_points_per_voxel);
  readLocalizationNumber(block, "init_coarse_gate", loc.init_coarse_gate);
  readLocalizationNumber(block, "init_coarse_voxel", loc.init_coarse_voxel);
  readLocalizationNumber(block, "init_fine_gate", loc.init_fine_gate);
  readLocalizationNumber(block, "init_fine_voxel", loc.init_fine_voxel);
  readLocalizationCount(block, "init_reg_iterations", loc.init_reg_iterations);
  readLocalizationCount(block, "init_optimizer_iterations",
                        loc.init_optimizer_iterations);
  readLocalizationNumber(block, "init_heading_step", loc.init_heading_step);
  readLocalizationNumber(block, "init_position_step", loc.init_position_step);
  readLocalizationCount(block, "init_max_candidates", loc.init_max_candidates);
  readLocalizationCount(block, "init_refine_candidates",
                        loc.init_refine_candidates);
  readLocalizationCount(block, "init_max_refinements",
                        loc.init_max_refinements);
  readLocalizationNumber(block, "init_separation_distance",
                         loc.init_separation_distance);
  readLocalizationNumber(block, "init_separation_angle",
                         loc.init_separation_angle);
  readLocalizationNumber(block, "init_uniqueness_ratio",
                         loc.init_uniqueness_ratio);
  readLocalizationNumber(block, "init_min_translation_information",
                         loc.init_min_translation_information);
  readLocalizationNumber(block, "init_min_rotation_information",
                         loc.init_min_rotation_information);
  readLocalizationNumber(block, "still_max_gyro", loc.still_max_gyro);
  readLocalizationNumber(block, "still_max_accel_deviation",
                         loc.still_max_accel_deviation);
  readLocalizationCount(block, "still_motion_samples",
                        loc.still_motion_samples);
  readLocalizationNumber(block, "lost_min_matched_fraction",
                         loc.lost_min_matched_fraction);
  readLocalizationNumber(block, "lost_max_rms", loc.lost_max_rms);
  readLocalizationCount(block, "lost_scans", loc.lost_scans);
  readLocalizationNumber(block, "recover_min_matched_fraction",
                         loc.recover_min_matched_fraction);
  readLocalizationNumber(block, "recover_max_rms", loc.recover_max_rms);
  readLocalizationCount(block, "recover_scans", loc.recover_scans);
  readLocalizationNumber(block, "lost_timeout_s", loc.lost_timeout_s);
  return loc;
}
} // namespace

void validateDeskewTranslation(const SlamConfiguration &config) {
  if (!config.preprocessor.deskew_translation) {
    return;
  }
  if (!config.preprocessor.deskew) {
    throw std::runtime_error("preprocessor.deskew_translation needs "
                             "preprocessor.deskew to be on");
  }
  if (config.preprocessor.points_per_second == 0) {
    throw std::runtime_error("preprocessor.deskew_translation needs "
                             "preprocessor.points_per_second > 0 (the point "
                             "times)");
  }
  if (!config.with_imu) {
    throw std::runtime_error("preprocessor.deskew_translation needs imu to be "
                             "on (the velocity and the gyro bias come from "
                             "the IMU)");
  }
}

void validateLocalization(const SlamConfiguration &config) {
  const auto &loc = config.localization;
  const auto fail = [](const std::string &key, const std::string &what) {
    throw std::runtime_error("localization." + key + " " + what);
  };
  const auto finite = [&](const char *key, double value) {
    if (!std::isfinite(value)) {
      fail(key, "must be a finite number");
    }
  };
  const auto at_least_zero = [&](const char *key, double value) {
    finite(key, value);
    if (value < 0.0) {
      fail(key, "must be >= 0");
    }
  };
  const auto positive = [&](const char *key, double value) {
    finite(key, value);
    if (value <= 0.0) {
      fail(key, "must be > 0");
    }
  };
  const auto fraction = [&](const char *key, double value) {
    finite(key, value);
    if (value < 0.0 || value > 1.0) {
      fail(key, "must be in [0, 1]");
    }
  };
  const auto at_least_one = [&](const char *key, unsigned int value) {
    if (value < 1) {
      fail(key, "must be >= 1");
    }
  };

  finite("initial_pose[0] (x)", loc.initial_pose.x);
  finite("initial_pose[1] (y)", loc.initial_pose.y);
  finite("initial_pose[2] (z)", loc.initial_pose.z);
  finite("initial_pose[3] (heading)", loc.initial_pose.heading);
  at_least_zero("initial_position_sigma", loc.initial_position_sigma);
  at_least_zero("initial_heading_sigma", loc.initial_heading_sigma);
  at_least_one("init_scans", loc.init_scans);
  at_least_one("init_attempts", loc.init_attempts);
  fraction("init_min_matched_fraction", loc.init_min_matched_fraction);
  positive("init_max_rms", loc.init_max_rms);
  positive("init_coarse_resolution", loc.init_coarse_resolution);
  at_least_one("init_coarse_max_points_per_voxel",
               loc.init_coarse_max_points_per_voxel);
  positive("init_coarse_gate", loc.init_coarse_gate);
  positive("init_coarse_voxel", loc.init_coarse_voxel);
  positive("init_fine_gate", loc.init_fine_gate);
  positive("init_fine_voxel", loc.init_fine_voxel);
  if (loc.init_fine_voxel > loc.init_coarse_voxel) {
    fail("init_fine_voxel", "must be <= localization.init_coarse_voxel (the "
                            "fine stage uses the finer thinning)");
  }
  at_least_one("init_reg_iterations", loc.init_reg_iterations);
  at_least_one("init_optimizer_iterations", loc.init_optimizer_iterations);
  positive("init_heading_step", loc.init_heading_step);
  positive("init_position_step", loc.init_position_step);
  at_least_one("init_max_candidates", loc.init_max_candidates);
  at_least_one("init_refine_candidates", loc.init_refine_candidates);
  at_least_one("init_max_refinements", loc.init_max_refinements);
  if (loc.init_max_refinements < loc.init_refine_candidates) {
    fail("init_max_refinements",
         "must be >= localization.init_refine_candidates (every distinct "
         "result needs a coarse refinement)");
  }
  positive("init_separation_distance", loc.init_separation_distance);
  positive("init_separation_angle", loc.init_separation_angle);
  finite("init_uniqueness_ratio", loc.init_uniqueness_ratio);
  if (loc.init_uniqueness_ratio < 1.0) {
    fail("init_uniqueness_ratio", "must be >= 1");
  }
  at_least_zero("init_min_translation_information",
                loc.init_min_translation_information);
  at_least_zero("init_min_rotation_information",
                loc.init_min_rotation_information);
  positive("still_max_gyro", loc.still_max_gyro);
  positive("still_max_accel_deviation", loc.still_max_accel_deviation);
  at_least_one("still_motion_samples", loc.still_motion_samples);
  fraction("lost_min_matched_fraction", loc.lost_min_matched_fraction);
  positive("lost_max_rms", loc.lost_max_rms);
  at_least_one("lost_scans", loc.lost_scans);
  fraction("recover_min_matched_fraction", loc.recover_min_matched_fraction);
  positive("recover_max_rms", loc.recover_max_rms);
  at_least_one("recover_scans", loc.recover_scans);
  positive("lost_timeout_s", loc.lost_timeout_s);
  // Hysteresis: recovering must be harder than getting lost, or the state
  // would flip on every scan near the gate.
  if (loc.recover_min_matched_fraction < loc.lost_min_matched_fraction) {
    fail("recover_min_matched_fraction",
         "must be >= localization.lost_min_matched_fraction (recovering must "
         "be at least as strict as getting lost)");
  }
  if (loc.recover_max_rms > loc.lost_max_rms) {
    fail("recover_max_rms", "must be <= localization.lost_max_rms (recovering "
                            "must be at least as strict as getting lost)");
  }

  if (config.mode != SlamMode::Localization) {
    return;
  }
  if (loc.map.empty()) {
    throw std::runtime_error(
        "slam.mode localization needs localization.map (the PLY of the map "
        "to localize in)");
  }
  if (!config.with_imu) {
    throw std::runtime_error("slam.mode localization needs imu to be on (the "
                             "orientation and the motion prior come from the "
                             "IMU)");
  }
  if (!config.with_lidar) {
    throw std::runtime_error(
        "slam.mode localization needs lidar to be on (every scan is "
        "registered against the map)");
  }
}

std::optional<InitialPose> parseInitialPose(std::string_view text) {
  std::array<double, 4> values{};
  for (std::size_t i = 0; i < values.size(); ++i) {
    const bool last = i + 1 == values.size();
    const std::size_t comma = text.find(',');
    if (last != (comma == std::string_view::npos)) {
      return std::nullopt; // too few or too many numbers
    }
    const std::string_view field = text.substr(0, comma);
    const auto [end, error] =
        std::from_chars(field.data(), field.data() + field.size(), values[i]);
    if (field.empty() || error != std::errc{} ||
        end != field.data() + field.size() || !std::isfinite(values[i])) {
      return std::nullopt;
    }
    if (!last) {
      text.remove_prefix(comma + 1);
    }
  }
  return InitialPose{
      .x = values[0], .y = values[1], .z = values[2], .heading = values[3]};
}

void applyLocalizationOverrides(SlamConfiguration &config,
                                const LocalizationOverrides &overrides) {
  if (overrides.map.has_value() && overrides.mode == SlamMode::Mapping) {
    throw std::runtime_error("--map names a map to localize in, which "
                             "contradicts --mode mapping");
  }
  if (overrides.mode.has_value()) {
    config.mode = *overrides.mode;
  }
  if (overrides.map.has_value()) {
    config.mode = SlamMode::Localization;
    config.localization.map = *overrides.map;
  }
  if (overrides.initial_pose.has_value()) {
    if (config.mode != SlamMode::Localization) {
      throw std::runtime_error("--initial-pose needs a localization start "
                               "(--mode localization or --map)");
    }
    config.localization.initial_pose = *overrides.initial_pose;
  }
  validateLocalization(config);
}

JsonConfig::JsonConfig(const std::filesystem::path &config_file)
    : config_file_(config_file) {}

void JsonConfig::load() {
  Json::Value root;
  std::ifstream file(config_file_);
  file >> root;

  if (root["imu"].empty()) {
    throw std::runtime_error("Empty imu setting");
  }
  if (root["lidar"].empty()) {
    throw std::runtime_error("Empty lidar setting");
  }
  config_.with_imu = root["imu"].asBool();
  config_.with_lidar = root["lidar"].asBool();
  if (const auto &camera = root["camera"]; !camera.isNull()) {
    if (!camera.isBool()) {
      throw std::runtime_error("Invalid camera setting: expected on/off");
    }
    config_.with_camera = camera.asBool();
  }
  if (root["imu_acceleration_scale"].empty()) {
    throw std::runtime_error("Empty imu_acceleration_scale setting");
  }
  config_.imu_acceleration_scale = root["imu_acceleration_scale"].asDouble();
  if (!std::isfinite(config_.imu_acceleration_scale) ||
      config_.imu_acceleration_scale <= 0.0) {
    throw std::runtime_error("Invalid imu_acceleration_scale setting");
  }
  config_.imu_extrinsic = parseImuExtrinsic(root["imu_extrinsic"]);

  if (root["log_level"].empty()) {
    throw std::runtime_error("Empty log_level setting");
  }
  config_.log_level = parseLogLevel(root["log_level"].asString());

  if (root["map_type"].empty()) {
    throw std::runtime_error("Empty map_type setting");
  }
  const auto &map_type = root["map_type"].asString();
  if (map_type == "voxel") {
    config_.map_type = MapType::Voxel;
  } else {
    throw std::runtime_error("Invalid map_type field: " + map_type);
  }
  config_.remote_scanner = root["remote_scanner"].asString();

  if (config_.remote_scanner.empty() ||
      !isValidIPAndPort(config_.remote_scanner)) {
    throw std::runtime_error("Invalid Remote Scan IP: " +
                             config_.remote_scanner);
  }
  // Preprocessor parameters

  if (root["preprocessor"]["voxel_size"].empty()) {
    throw std::runtime_error("Empty preprocessor voxel_size setting");
  }
  if (root["preprocessor"]["min_distance_to_center"].empty()) {
    throw std::runtime_error(
        "Empty preprocessor min_distance_to_center setting");
  }
  if (root["preprocessor"]["downsample_filter"].empty()) {
    throw std::runtime_error("Empty preprocessor downsample_filter setting");
  }
  if (root["preprocessor"]["deskew"].empty()) {
    throw std::runtime_error("Empty preprocessor deskew setting");
  }
  if (root["preprocessor"]["min_intensity"].empty()) {
    throw std::runtime_error("Empty preprocessor min_intensity setting");
  }
  config_.preprocessor.voxel_size =
      root["preprocessor"]["voxel_size"].asFloat();
  if (!std::isfinite(config_.preprocessor.voxel_size) ||
      config_.preprocessor.voxel_size <= 0.0F) {
    throw std::runtime_error("Invalid preprocessor voxel_size setting");
  }
  config_.preprocessor.min_distance_to_center =
      root["preprocessor"]["min_distance_to_center"].asFloat();
  config_.preprocessor.min_intensity =
      root["preprocessor"]["min_intensity"].asFloat();

  config_.preprocessor.downsample_filter = parseDownsampleFilter(
      root["preprocessor"]["downsample_filter"].asString());

  if (!root["preprocessor"]["deskew"].isBool()) {
    throw std::runtime_error(
        "Invalid preprocessor deskew setting: expected on/off");
  }
  config_.preprocessor.deskew = root["preprocessor"]["deskew"].asBool();
  if (config_.preprocessor.min_distance_to_center < 0.0F) {
    throw std::runtime_error(
        "Invalid preprocessor min_distance_to_center setting");
  }

  if (root["preprocessor"]["points_per_second"].empty()) {
    throw std::runtime_error("Empty preprocessor points_per_second setting");
  }
  config_.preprocessor.points_per_second =
      root["preprocessor"]["points_per_second"].asUInt();

  // Optional. Absent: on exactly when the keys it needs allow it (deskew,
  // points_per_second > 0 and imu, the last one parsed above), never an error,
  // so a config without an IMU loads as before. Present: taken as written and
  // validated below.
  if (root["preprocessor"].isMember("deskew_translation")) {
    if (!root["preprocessor"]["deskew_translation"].isBool()) {
      throw std::runtime_error(
          "Invalid preprocessor deskew_translation setting: expected on/off");
    }
    config_.preprocessor.deskew_translation =
        root["preprocessor"]["deskew_translation"].asBool();
  } else {
    config_.preprocessor.deskew_translation =
        config_.preprocessor.deskew &&
        config_.preprocessor.points_per_second > 0 && config_.with_imu;
  }
  validateDeskewTranslation(config_);

  // Map parameters
  if (root["map"]["resolution"].empty()) {
    throw std::runtime_error("Empty map resolution setting");
  }

  if (root["map"]["max_points_per_voxel"].empty()) {
    throw std::runtime_error("Empty map max_points_per_voxel setting");
  }
  config_.map_parameters.resolution = root["map"]["resolution"].asFloat();
  config_.map_parameters.max_points_per_voxel =
      root["map"]["max_points_per_voxel"].asUInt();
  if (!root["map"]["max_range"].empty()) {
    config_.map_parameters.max_range = root["map"]["max_range"].asFloat();
  }
  if (!root["map"]["max_voxels"].empty()) {
    config_.map_parameters.max_voxels = root["map"]["max_voxels"].asUInt();
  }
  if (!root["map"]["search_radius"].empty()) {
    const auto &search_radius = root["map"]["search_radius"];
    // jsoncpp's isInt()/isIntegral() accept 2.0; only a JSON integer token
    // (intValue/uintValue) is a valid radius.
    const bool is_integer_token = search_radius.type() == Json::intValue ||
                                  search_radius.type() == Json::uintValue;
    if (!is_integer_token || search_radius.asDouble() < 0.0 ||
        search_radius.asDouble() > MapParameters::kMaxSearchRadius) {
      throw std::runtime_error(
          "Invalid map search_radius: expected an integer in [0, " +
          std::to_string(MapParameters::kMaxSearchRadius) + "]");
    }
    config_.map_parameters.search_radius = search_radius.asInt();
  }
  if (!std::isfinite(config_.map_parameters.resolution) ||
      config_.map_parameters.resolution <= 0.0F ||
      config_.map_parameters.max_points_per_voxel == 0 ||
      !std::isfinite(config_.map_parameters.max_range) ||
      config_.map_parameters.max_range < 0.0F) {
    throw std::runtime_error("Invalid map parameters");
  }

  // Slam parameters
  if (root["slam"]["optimizer_iterations"].empty()) {
    throw std::runtime_error("Empty slam optimizer_iterations setting");
  }
  if (root["slam"]["reg_iterations"].empty()) {
    throw std::runtime_error("Empty slam reg_iterations setting");
  }
  if (root["slam"]["max_correspondence_distance"].empty()) {
    throw std::runtime_error("Empty slam max_correspondence_distance setting");
  }
  config_.parameters.opt_iterations =
      root["slam"]["optimizer_iterations"].asUInt();
  config_.parameters.reg_iterations = root["slam"]["reg_iterations"].asUInt();
  config_.parameters.max_correspondence_distance =
      root["slam"]["max_correspondence_distance"].asFloat();

  if (!root["slam"]["imu_fusion"].empty()) {
    if (!root["slam"]["imu_fusion"].isString()) {
      throw std::runtime_error("Invalid slam imu_fusion: expected a string");
    }
    config_.parameters.imu_fusion =
        parseImuFusion(root["slam"]["imu_fusion"].asString());
  }

  if (!root["slam"]["strategy"].empty()) {
    if (!root["slam"]["strategy"].isString()) {
      throw std::runtime_error("Invalid slam strategy: expected a string");
    }
    config_.strategy =
        parseSlamStrategyKey(root["slam"]["strategy"].asString());
  }
  if (!root["slam"]["mode"].empty()) {
    if (!root["slam"]["mode"].isString()) {
      throw std::runtime_error("Invalid slam mode: expected a string "
                               "(\"mapping\" or \"localization\")");
    }
    config_.mode = parseSlamModeKey(root["slam"]["mode"].asString());
  }
  config_.pose_graph = parsePoseGraph(root["pose_graph"]);
  // Parsed in every mode, so a typo is found before a runtime switch needs the
  // block; a relative map is relative to this file.
  config_.localization =
      parseLocalization(root["localization"], config_file_.parent_path());
  validateLocalization(config_);
  // Keyframe mini maps are thinned at the registration map's resolution (there
  // is no separate pose_graph key for it).
  config_.pose_graph.mini_map_voxel_size = config_.map_parameters.resolution;
  config_.pose_graph.max_points_per_voxel =
      config_.map_parameters.max_points_per_voxel;

  if (!root["slam"]["num_threads"].empty()) {
    const auto &num_threads = root["slam"]["num_threads"];
    if (!num_threads.isIntegral() || num_threads.asDouble() < 0.0 ||
        num_threads.asDouble() > kMaxThreads) {
      throw std::runtime_error("Invalid slam num_threads: expected an integer "
                               "in [0, " +
                               std::to_string(kMaxThreads) + "]");
    }
    config_.parameters.num_threads = num_threads.asUInt();
  }

  // SYCL was removed again: say so for the keys it had, since a leftover
  // top-level block would otherwise be ignored silently.
  if (root["slam"].isMember("backend")) {
    throw std::runtime_error(
        "slam.backend was removed: SYCL is gone, mslam runs on the host; "
        "use slam.num_threads for threads");
  }
  if (root.isMember("sycl")) {
    throw std::runtime_error(
        "the \"sycl\" block was removed: SYCL is gone; use slam.num_threads "
        "for threads");
  }
  if (std::getenv("MSLAM_SYCL") != nullptr) {
    std::cerr << "warning: MSLAM_SYCL is ignored, SYCL was removed\n";
  }

  if (config_.parameters.opt_iterations <= 0) {
    throw std::runtime_error("Invalid optimizer iterations: " +
                             std::to_string(config_.parameters.opt_iterations));
  }
}
} // namespace mslam
