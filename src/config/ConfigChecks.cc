#include "mslam/config/ConfigChecks.hh"

#include "mslam/utils/CommandLine.hh"

#include <array>
#include <cmath>
#include <stdexcept>

namespace mslam {

namespace {

// The range checks of the localization block; every one names the key.
[[noreturn]] void fail(const std::string &key, const std::string &what) {
  throw std::runtime_error("localization." + key + " " + what);
}

void finite(const char *key, double value) {
  if (!std::isfinite(value)) {
    fail(key, "must be a finite number");
  }
}

void atLeastZero(const char *key, double value) {
  finite(key, value);
  if (value < 0.0) {
    fail(key, "must be >= 0");
  }
}

void positive(const char *key, double value) {
  finite(key, value);
  if (value <= 0.0) {
    fail(key, "must be > 0");
  }
}

void fraction(const char *key, double value) {
  finite(key, value);
  if (value < 0.0 || value > 1.0) {
    fail(key, "must be in [0, 1]");
  }
}

void atLeastOne(const char *key, unsigned int value) {
  if (value < 1) {
    fail(key, "must be >= 1");
  }
}

void checkHint(const LocalizationParameters &loc) {
  finite("initial_pose[0] (x)", loc.initial_pose.x);
  finite("initial_pose[1] (y)", loc.initial_pose.y);
  finite("initial_pose[2] (z)", loc.initial_pose.z);
  finite("initial_pose[3] (heading)", loc.initial_pose.heading);
  atLeastZero("initial_position_sigma", loc.initial_position_sigma);
  atLeastZero("initial_heading_sigma", loc.initial_heading_sigma);
}

void checkInitialAlignment(const LocalizationParameters &loc) {
  atLeastOne("init_scans", loc.init_scans);
  atLeastOne("init_attempts", loc.init_attempts);
  fraction("init_min_matched_fraction", loc.init_min_matched_fraction);
  positive("init_max_rms", loc.init_max_rms);
  positive("init_coarse_resolution", loc.init_coarse_resolution);
  atLeastOne("init_coarse_max_points_per_voxel",
             loc.init_coarse_max_points_per_voxel);
  positive("init_coarse_gate", loc.init_coarse_gate);
  positive("init_coarse_voxel", loc.init_coarse_voxel);
  positive("init_fine_gate", loc.init_fine_gate);
  positive("init_fine_voxel", loc.init_fine_voxel);
  if (loc.init_fine_voxel > loc.init_coarse_voxel) {
    fail("init_fine_voxel", "must be <= localization.init_coarse_voxel (the "
                            "fine stage uses the finer thinning)");
  }
  atLeastOne("init_reg_iterations", loc.init_reg_iterations);
  atLeastOne("init_optimizer_iterations", loc.init_optimizer_iterations);
  positive("init_heading_step", loc.init_heading_step);
  positive("init_position_step", loc.init_position_step);
  atLeastOne("init_max_candidates", loc.init_max_candidates);
  atLeastOne("init_refine_candidates", loc.init_refine_candidates);
  atLeastOne("init_max_refinements", loc.init_max_refinements);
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
  atLeastZero("init_min_translation_information",
              loc.init_min_translation_information);
  atLeastZero("init_min_rotation_information",
              loc.init_min_rotation_information);
}

// The stillness, lost and recovery settings.
void checkTracking(const LocalizationParameters &loc) {
  positive("still_max_gyro", loc.still_max_gyro);
  positive("still_max_accel_deviation", loc.still_max_accel_deviation);
  atLeastOne("still_motion_samples", loc.still_motion_samples);
  fraction("lost_min_matched_fraction", loc.lost_min_matched_fraction);
  positive("lost_max_rms", loc.lost_max_rms);
  atLeastOne("lost_scans", loc.lost_scans);
  fraction("recover_min_matched_fraction", loc.recover_min_matched_fraction);
  positive("recover_max_rms", loc.recover_max_rms);
  atLeastOne("recover_scans", loc.recover_scans);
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
}

// What a localization start needs on top of the block itself.
void checkLocalizationStart(const SlamConfiguration &config) {
  const auto &loc = config.localization;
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
  checkHint(config.localization);
  checkInitialAlignment(config.localization);
  checkTracking(config.localization);
  checkLocalizationStart(config);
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
    const auto number = cli::parseNumber<double>(field);
    if (!number || !std::isfinite(*number)) {
      return std::nullopt;
    }
    values[i] = *number;
    if (!last) {
      text.remove_prefix(comma + 1);
    }
  }
  return InitialPose{
      .x = values[0], .y = values[1], .z = values[2], .heading = values[3]};
}

std::vector<ConfigOverride>
applyLocalizationOverrides(SlamConfiguration &config,
                           const LocalizationOverrides &overrides) {
  if (overrides.map.has_value() && overrides.mode == SlamMode::Mapping) {
    throw std::runtime_error("--map names a map to localize in, which "
                             "contradicts --mode mapping");
  }
  std::vector<ConfigOverride> set;
  const auto record = [&set](const char *key, Json::Value value) {
    set.push_back({key, std::move(value), "command line"});
  };
  if (overrides.mode.has_value()) {
    config.mode = *overrides.mode;
  }
  if (overrides.map.has_value()) {
    config.mode = SlamMode::Localization;
    config.localization.map = *overrides.map;
  }
  if (overrides.mode.has_value() || overrides.map.has_value()) {
    record("slam.mode", std::string(toString(config.mode)));
  }
  if (overrides.map.has_value()) {
    record("localization.map", *overrides.map);
  }
  if (overrides.initial_pose.has_value()) {
    if (config.mode != SlamMode::Localization) {
      throw std::runtime_error("--initial-pose needs a localization start "
                               "(--mode localization or --map)");
    }
    const InitialPose &pose = *overrides.initial_pose;
    config.localization.initial_pose = pose;
    Json::Value value(Json::arrayValue);
    for (const double v : {pose.x, pose.y, pose.z, pose.heading}) {
      value.append(v);
    }
    record("localization.initial_pose", std::move(value));
  }
  validateLocalization(config);
  return set;
}

} // namespace mslam
