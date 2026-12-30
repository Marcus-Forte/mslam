#include "mslam/config/JsonConfig.hh"

#include "jsoncpp/json/reader.h"
#include "mslam/config/CameraConfig.hh"
#include "mslam/config/JsonSection.hh"
#include "mslam/config/Validation.hh"

#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <span>
#include <sstream>
#include <stdexcept>

namespace mslam {

namespace {

// Upper bound of slam.num_threads, only to reject nonsense.
constexpr unsigned kMaxThreads = 256;
// Largest accepted |component| of imu_extrinsic.translation (m): far above any
// sensor head, and it catches a translation written in millimetres.
constexpr double kMaxExtrinsicTranslation = 10.0;
constexpr double kInf = std::numeric_limits<double>::infinity();

// A section of the SLAM config with its typed reads. An error names the
// section and the key as "Invalid <section> <key> setting". The number() and
// count() keys are optional: absent (or null), `value` keeps its default.
class Section : public JsonSection {
public:
  using JsonSection::JsonSection;

  Section section(const char *key) { return Section(at(key), key); }

  [[noreturn]] void invalid(const char *key,
                            std::string_view expected = {}) const {
    std::string message = "Invalid " + label(key) + " setting";
    if (!expected.empty()) {
      message += ": expected ";
      message += expected;
    }
    throw std::runtime_error(message);
  }

  /// The member @p key, which must be there.
  Json::Value &require(const char *key) {
    Json::Value &node = at(key);
    if (node.empty()) {
      throw std::runtime_error("Empty " + label(key) + " setting");
    }
    return node;
  }

  /// The member @p key as a boolean; anything else, null included, is refused.
  bool boolean(const char *key) {
    if (!at(key).isBool()) {
      invalid(key, "on/off");
    }
    return at(key).asBool();
  }

  /// A finite number in (min, max], or [min, max] when `min_inclusive`.
  void number(const char *key, double &value, double min, double max,
              bool min_inclusive) {
    const Json::Value &node = at(key);
    if (node.isNull()) {
      return;
    }
    const double v = node.isNumeric() ? node.asDouble() : std::nan("");
    if (!std::isfinite(v) || v > max || (min_inclusive ? v < min : v <= min)) {
      invalid(key);
    }
    value = v;
  }

  /// An integer token in [min, max].
  void count(const char *key, unsigned int &value, unsigned int min,
             unsigned int max) {
    const Json::Value &node = at(key);
    if (node.isNull()) {
      return;
    }
    if (!isIntegerToken(node) || node.asDouble() < min ||
        node.asDouble() > max) {
      invalid(key, "an integer in [" + std::to_string(min) + ", " +
                       std::to_string(max) + "]");
    }
    value = node.asUInt();
  }

  /// An optional string key: nullopt when empty(). @p hint is appended to the
  /// error for another type.
  std::optional<std::string> text(const char *key, std::string_view hint = {}) {
    const Json::Value &node = at(key);
    if (node.empty()) {
      return std::nullopt;
    }
    if (!node.isString()) {
      throw std::runtime_error("Invalid " + label(key) + ": expected a string" +
                               std::string(hint));
    }
    return node.asString();
  }

private:
  // "<section> <key>", as the messages of the SLAM config name a key.
  std::string label(const char *key) const {
    return name().empty() ? std::string(key) : name() + " " + key;
  }
};

DownsampleFilter parseDownsampleFilter(const std::string &filter) {
  if (filter == "voxel_grid") {
    return DownsampleFilter::VoxelGrid;
  }
  if (filter == "voxel_hash" || filter == "voxel_first_point") {
    return DownsampleFilter::VoxelHash;
  }

  throw std::runtime_error("Invalid preprocessor downsample_filter: " + filter);
}

ImuFusion parseImuFusion(const std::string &fusion) {
  if (fusion == "preintegration_factor") {
    return ImuFusion::PreintegrationFactor;
  }
  if (fusion == "dead_reckoning") {
    return ImuFusion::DeadReckoning;
  }

  throw std::runtime_error("Invalid slam imu_fusion: " + fusion);
}

SlamStrategy parseSlamStrategyKey(const std::string &strategy) {
  if (const auto parsed = parseSlamStrategy(strategy)) {
    return *parsed;
  }

  throw std::runtime_error("Invalid slam strategy: " + strategy);
}

RegistrationMetric parseRegistrationMetricKey(const std::string &metric) {
  if (const auto parsed = parseRegistrationMetric(metric)) {
    return *parsed;
  }

  throw std::runtime_error(
      "Invalid slam registration_metric: " + metric +
      " (expected \"point_to_plane\" or \"point_to_point\")");
}

SlamMode parseSlamModeKey(const std::string &mode) {
  if (const auto parsed = parseSlamMode(mode)) {
    return *parsed;
  }

  throw std::runtime_error("Invalid slam mode: " + mode +
                           " (expected \"mapping\" or \"localization\")");
}

// `key` of the imu_extrinsic block: absent leaves `value` untouched, otherwise
// an array of three finite numbers, each within `limit` in magnitude.
void parseExtrinsicTriple(Section &block, const char *key,
                          std::array<double, 3> &value, double limit,
                          const char *expected) {
  const Json::Value &node = block.at(key);
  if (node.isNull()) {
    return;
  }
  if (!readFiniteNumbers(node, value, limit)) {
    block.invalid(key, expected);
  }
}

std::optional<ImuExtrinsic> parseImuExtrinsic(Section block) {
  if (block.value().isNull()) {
    return std::nullopt;
  }
  if (!block.value().isObject()) {
    throw std::runtime_error(
        "Invalid imu_extrinsic setting: expected an object with translation "
        "and rotation");
  }
  block.rejectUnknownKeys({"translation", "rotation"}, "config");
  ImuExtrinsic extrinsic;
  parseExtrinsicTriple(block, "translation", extrinsic.translation,
                       kMaxExtrinsicTranslation,
                       "an array of 3 finite numbers [x, y, z], the IMU's "
                       "position in the LiDAR frame in metres (each at most "
                       "10 m)");
  parseExtrinsicTriple(block, "rotation", extrinsic.rotation,
                       std::numeric_limits<double>::max(),
                       "an array of 3 finite numbers [roll, pitch, yaw] in "
                       "radians (R = Rx * Ry * Rz)");
  return extrinsic;
}

// The keys of the top level that are not a section of their own.
void parseTopLevel(Section &root, SlamConfiguration &config) {
  root.require("imu");
  root.require("lidar");
  config.with_imu = root.at("imu").asBool();
  config.with_lidar = root.at("lidar").asBool();
  if (!root.at("camera").isNull()) {
    config.with_camera = root.boolean("camera");
  }
  if (Section block = root.section("camera_calibration");
      !block.value().isNull()) {
    config.camera_calibration = parseCameraCalibration(block);
  }
  config.imu_acceleration_scale =
      root.require("imu_acceleration_scale").asDouble();
  if (!std::isfinite(config.imu_acceleration_scale) ||
      config.imu_acceleration_scale <= 0.0) {
    root.invalid("imu_acceleration_scale");
  }
  config.imu_extrinsic = parseImuExtrinsic(root.section("imu_extrinsic"));

  config.log_level = parseLogLevel(root.require("log_level").asString());

  const std::string map_type = root.require("map_type").asString();
  if (map_type != "voxel") {
    throw std::runtime_error("Invalid map_type field: " + map_type);
  }
  config.remote_scanner = root.at("remote_scanner").asString();

  if (config.remote_scanner.empty() ||
      !isValidIPAndPort(config.remote_scanner)) {
    throw std::runtime_error("Invalid Remote Scan IP: " +
                             config.remote_scanner);
  }
}

// `with_imu` of the configuration must be parsed already: it decides the
// default of deskew_translation.
void parsePreprocessor(Section block, SlamConfiguration &config) {
  auto &preprocessor = config.preprocessor;
  for (const char *key : {"voxel_size", "min_distance_to_center",
                          "downsample_filter", "deskew", "min_intensity"}) {
    block.require(key);
  }
  preprocessor.voxel_size = block.at("voxel_size").asFloat();
  if (!std::isfinite(preprocessor.voxel_size) ||
      preprocessor.voxel_size <= 0.0F) {
    block.invalid("voxel_size");
  }
  preprocessor.min_distance_to_center =
      block.at("min_distance_to_center").asFloat();
  preprocessor.min_intensity = block.at("min_intensity").asFloat();
  preprocessor.downsample_filter =
      parseDownsampleFilter(block.at("downsample_filter").asString());
  preprocessor.deskew = block.boolean("deskew");
  if (preprocessor.min_distance_to_center < 0.0F) {
    block.invalid("min_distance_to_center");
  }
  preprocessor.points_per_second = block.require("points_per_second").asUInt();

  // Optional. Absent: on exactly when the keys it needs allow it (deskew,
  // points_per_second > 0 and imu), never an error, so a config without an IMU
  // loads as before. Present: taken as written, validated by the caller.
  preprocessor.deskew_translation =
      block.has("deskew_translation")
          ? block.boolean("deskew_translation")
          : preprocessor.deskew && preprocessor.points_per_second > 0 &&
                config.with_imu;
}

void parseMap(Section block, MapParameters &map) {
  block.require("resolution");
  block.require("max_points_per_voxel");
  map.resolution = block.at("resolution").asFloat();
  map.max_points_per_voxel = block.at("max_points_per_voxel").asUInt();
  if (!block.at("max_range").empty()) {
    map.max_range = block.at("max_range").asFloat();
  }
  if (!block.at("max_voxels").empty()) {
    map.max_voxels = block.at("max_voxels").asUInt();
  }
  if (const Json::Value &radius = block.at("search_radius"); !radius.empty()) {
    if (!isIntegerToken(radius) || radius.asDouble() < 0.0 ||
        radius.asDouble() > MapParameters::kMaxSearchRadius) {
      throw std::runtime_error(
          "Invalid map search_radius: expected an integer in [0, " +
          std::to_string(MapParameters::kMaxSearchRadius) + "]");
    }
    map.search_radius = radius.asInt();
  }
  if (!std::isfinite(map.resolution) || map.resolution <= 0.0F ||
      map.max_points_per_voxel == 0 || !std::isfinite(map.max_range) ||
      map.max_range < 0.0F) {
    throw std::runtime_error("Invalid map parameters");
  }
}

// The keys of `slam` except num_threads, which is read after the other blocks.
void parseSlam(Section &block, SlamConfiguration &config) {
  block.require("optimizer_iterations");
  block.require("reg_iterations");
  block.require("max_correspondence_distance");
  auto &parameters = config.parameters;
  parameters.opt_iterations = block.at("optimizer_iterations").asUInt();
  parameters.reg_iterations = block.at("reg_iterations").asUInt();
  parameters.max_correspondence_distance =
      block.at("max_correspondence_distance").asFloat();

  if (const auto fusion = block.text("imu_fusion")) {
    parameters.imu_fusion = parseImuFusion(*fusion);
  }
  if (const auto metric =
          block.text("registration_metric",
                     " (\"point_to_plane\" or \"point_to_point\")")) {
    parameters.registration_metric = parseRegistrationMetricKey(*metric);
  }
  if (const auto strategy = block.text("strategy")) {
    config.strategy = parseSlamStrategyKey(*strategy);
  }
  if (const auto mode =
          block.text("mode", " (\"mapping\" or \"localization\")")) {
    config.mode = parseSlamModeKey(*mode);
  }
}

void parseNumThreads(Section &block, SlamParameters &parameters) {
  const Json::Value &num_threads = block.at("num_threads");
  if (num_threads.empty()) {
    return;
  }
  if (!num_threads.isIntegral() || num_threads.asDouble() < 0.0 ||
      num_threads.asDouble() > kMaxThreads) {
    throw std::runtime_error("Invalid slam num_threads: expected an integer "
                             "in [0, " +
                             std::to_string(kMaxThreads) + "]");
  }
  parameters.num_threads = num_threads.asUInt();
}

PoseGraphParameters parsePoseGraph(Section block) {
  PoseGraphParameters pg;
  if (block.value().isNull()) {
    return pg;
  }
  if (!block.value().isObject()) {
    throw std::runtime_error("Invalid pose_graph setting: expected an object");
  }
  block.rejectUnknownKeys(
      {"keyframe_distance", "keyframe_angle", "keyframe_max_interval_s",
       "loop_search_radius", "loop_min_separation", "loop_submap_keyframes",
       "loop_max_rms", "loop_min_matched_fraction", "loop_sigma_translation",
       "loop_sigma_rotation", "odometry_sigma_translation",
       "odometry_sigma_rotation", "optimizer_iterations", "synchronous"},
      "config");
  constexpr double kPi = 3.14159265358979323846;
  block.number("keyframe_distance", pg.keyframe_distance, 0.0, kInf, false);
  block.number("keyframe_angle", pg.keyframe_angle, 0.0, kPi, false);
  block.number("keyframe_max_interval_s", pg.keyframe_max_interval_s, 0.0, kInf,
               true);
  block.number("loop_search_radius", pg.loop_search_radius, 0.0, kInf, false);
  block.count("loop_min_separation", pg.loop_min_separation, 1, 1000000);
  block.count("loop_submap_keyframes", pg.loop_submap_keyframes, 0, 1000);
  block.number("loop_max_rms", pg.loop_max_rms, 0.0, kInf, false);
  block.number("loop_min_matched_fraction", pg.loop_min_matched_fraction, 0.0,
               1.0, false);
  block.number("loop_sigma_translation", pg.loop_sigma_translation, 0.0, kInf,
               false);
  block.number("loop_sigma_rotation", pg.loop_sigma_rotation, 0.0, kInf, false);
  block.number("odometry_sigma_translation", pg.odometry_sigma_translation, 0.0,
               kInf, false);
  block.number("odometry_sigma_rotation", pg.odometry_sigma_rotation, 0.0, kInf,
               false);
  block.count("optimizer_iterations", pg.optimizer_iterations, 1, 10000);
  if (!block.at("synchronous").isNull()) {
    pg.synchronous = block.boolean("synchronous");
  }
  return pg;
}

// The localization block: the ranges of its numbers are checked by
// validateLocalization(), which also runs after the command-line overrides.
// Here they only have to be finite numbers and non-negative integers.
void finite(Section &block, const char *key, double &value) {
  block.number(key, value, -kInf, kInf, true);
}

void count(Section &block, const char *key, unsigned int &value) {
  block.count(key, value, 0, 1000000000);
}

// The optional path at @p key; empty without it. A relative one is joined to
// @p directory; with an empty one it stays as written, relative to the working
// directory.
std::string parsePath(Section &block, const char *key,
                      const std::filesystem::path &directory) {
  const Json::Value &node = block.at(key);
  if (node.isNull()) {
    return {};
  }
  if (!node.isString()) {
    block.invalid(key, "a path string");
  }
  std::filesystem::path path = node.asString();
  // It would name a folder "~".
  if (path == "~" || path.string().starts_with("~/")) {
    block.invalid(key, "a path (~ is not expanded)");
  }
  if (!path.empty() && path.is_relative()) {
    path = directory / path;
  }
  return path.string();
}

// The map and the hint.
void parseLocalizationStart(Section &block,
                            const std::filesystem::path &config_dir,
                            LocalizationParameters &loc) {
  loc.map = parsePath(block, "map", config_dir);

  if (const Json::Value &node = block.at("initial_pose"); !node.isNull()) {
    std::array<double, 4> pose{};
    if (!readFiniteNumbers(node, pose, std::numeric_limits<double>::max())) {
      block.invalid("initial_pose", "an array of 4 finite numbers "
                                    "[x, y, z, heading] (m, rad)");
    }
    loc.initial_pose = {
        .x = pose[0], .y = pose[1], .z = pose[2], .heading = pose[3]};
  }

  finite(block, "initial_position_sigma", loc.initial_position_sigma);
  finite(block, "initial_heading_sigma", loc.initial_heading_sigma);
}

void parseInitialAlignment(Section &block, LocalizationParameters &loc) {
  count(block, "init_scans", loc.init_scans);
  count(block, "init_attempts", loc.init_attempts);
  count(block, "init_min_matches", loc.init_min_matches);
  finite(block, "init_min_matched_fraction", loc.init_min_matched_fraction);
  finite(block, "init_max_rms", loc.init_max_rms);
  finite(block, "init_coarse_resolution", loc.init_coarse_resolution);
  count(block, "init_coarse_max_points_per_voxel",
        loc.init_coarse_max_points_per_voxel);
  finite(block, "init_coarse_gate", loc.init_coarse_gate);
  finite(block, "init_coarse_voxel", loc.init_coarse_voxel);
  finite(block, "init_fine_gate", loc.init_fine_gate);
  finite(block, "init_fine_voxel", loc.init_fine_voxel);
  count(block, "init_reg_iterations", loc.init_reg_iterations);
  count(block, "init_optimizer_iterations", loc.init_optimizer_iterations);
  finite(block, "init_heading_step", loc.init_heading_step);
  finite(block, "init_position_step", loc.init_position_step);
  count(block, "init_max_candidates", loc.init_max_candidates);
  count(block, "init_refine_candidates", loc.init_refine_candidates);
  count(block, "init_max_refinements", loc.init_max_refinements);
  finite(block, "init_separation_distance", loc.init_separation_distance);
  finite(block, "init_separation_angle", loc.init_separation_angle);
  finite(block, "init_uniqueness_ratio", loc.init_uniqueness_ratio);
  finite(block, "init_min_translation_information",
         loc.init_min_translation_information);
  finite(block, "init_min_rotation_information",
         loc.init_min_rotation_information);
}

// Stillness, lost and recovery.
void parseTracking(Section &block, LocalizationParameters &loc) {
  finite(block, "still_max_gyro", loc.still_max_gyro);
  finite(block, "still_max_accel_deviation", loc.still_max_accel_deviation);
  count(block, "still_motion_samples", loc.still_motion_samples);
  finite(block, "lost_min_matched_fraction", loc.lost_min_matched_fraction);
  finite(block, "lost_max_rms", loc.lost_max_rms);
  count(block, "lost_scans", loc.lost_scans);
  finite(block, "recover_min_matched_fraction",
         loc.recover_min_matched_fraction);
  finite(block, "recover_max_rms", loc.recover_max_rms);
  count(block, "recover_scans", loc.recover_scans);
  finite(block, "lost_timeout_s", loc.lost_timeout_s);
}

LocalizationParameters
parseLocalization(Section block, const std::filesystem::path &config_dir) {
  LocalizationParameters loc;
  if (block.value().isNull()) {
    return loc;
  }
  if (!block.value().isObject()) {
    throw std::runtime_error(
        "Invalid localization setting: expected an object");
  }
  block.rejectUnknownKeys({"map",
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
  parseLocalizationStart(block, config_dir, loc);
  parseInitialAlignment(block, loc);
  parseTracking(block, loc);
  return loc;
}

// SYCL was removed again: say so for the keys it had, since a leftover
// top-level block would otherwise be ignored silently.
void rejectRemovedKeys(const Section &root, const Section &slam) {
  if (slam.has("backend")) {
    throw std::runtime_error(
        "slam.backend was removed: SYCL is gone, mslam runs on the host; "
        "use slam.num_threads for threads");
  }
  if (root.has("sycl")) {
    throw std::runtime_error(
        "the \"sycl\" block was removed: SYCL is gone; use slam.num_threads "
        "for threads");
  }
  if (std::getenv("MSLAM_SYCL") != nullptr) {
    std::cerr << "warning: MSLAM_SYCL is ignored, SYCL was removed\n";
  }
}

// The order of the calls is the order in which errors are reported.
SlamConfiguration parseRoot(Json::Value &json,
                            const std::filesystem::path &map_directory) {
  Section root(json);

  SlamConfiguration config;
  parseTopLevel(root, config);
  config.runs_folder = parsePath(root, "runs_folder", {});
  parsePreprocessor(root.section("preprocessor"), config);
  validateDeskewTranslation(config);
  parseMap(root.section("map"), config.map_parameters);

  Section slam = root.section("slam");
  parseSlam(slam, config);
  config.pose_graph = parsePoseGraph(root.section("pose_graph"));
  // Parsed in every mode, so a typo is found before a runtime switch needs the
  // block.
  config.localization =
      parseLocalization(root.section("localization"), map_directory);
  validateLocalization(config);
  // Keyframe mini maps are thinned at the registration map's resolution (there
  // is no separate pose_graph key for it).
  config.pose_graph.mini_map_voxel_size = config.map_parameters.resolution;
  config.pose_graph.max_points_per_voxel =
      config.map_parameters.max_points_per_voxel;
  parseNumThreads(slam, config.parameters);
  rejectRemovedKeys(root, slam);

  if (config.parameters.opt_iterations <= 0) {
    throw std::runtime_error("Invalid optimizer iterations: " +
                             std::to_string(config.parameters.opt_iterations));
  }
  return config;
}

// Sets the member the dotted `key` names, making the objects on the way.
void setMember(Json::Value &json, std::string_view key,
               const Json::Value &value) {
  const std::size_t dot = key.find('.');
  if (dot == std::string_view::npos) {
    json[std::string(key)] = value;
    return;
  }
  setMember(json[std::string(key.substr(0, dot))], key.substr(dot + 1), value);
}

} // namespace

std::string readConfigText(const std::filesystem::path &path) {
  std::ifstream file(path, std::ios::binary);
  std::ostringstream text;
  if (!file || !(text << file.rdbuf())) {
    Json::throwRuntimeError("cannot read the config file " + path.string());
  }
  return std::move(text).str();
}

SlamConfiguration parseConfig(const std::string &text,
                              const std::filesystem::path &directory,
                              std::span<const ConfigOverride> overrides) {
  Json::Value json;
  std::istringstream stream(text);
  stream >> json;
  std::filesystem::path map_directory = directory;
  for (const ConfigOverride &override : overrides) {
    setMember(json, override.key, override.value);
    if (override.key == "localization.map") {
      map_directory.clear();
    }
  }
  return parseRoot(json, map_directory);
}

SlamConfiguration loadConfig(const std::filesystem::path &path) {
  return parseConfig(readConfigText(path), path.parent_path());
}

} // namespace mslam
