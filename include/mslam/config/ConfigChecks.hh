#pragma once

// The rules a configuration must satisfy beyond the form of each key, and the
// command-line overrides they are checked after. Library mslam_config.

#include "mslam/config/Configuration.hh"

#include "jsoncpp/json/value.h"

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace mslam {

/// Checks `preprocessor.deskew_translation` against the keys it needs: when it
/// is on, `preprocessor.deskew` must be on, `preprocessor.points_per_second`
/// must not be 0 and `imu` must be on (the translation is removed with the
/// IMU's velocity and bias, at the times the point rate gives).
/// \throws std::runtime_error naming the keys.
void validateDeskewTranslation(const SlamConfiguration &config);

/// Checks the `localization` block (parsed in every mode) and what a
/// localization start needs. Always: every value finite, the sigmas >= 0,
/// `init_scans`, `init_attempts`, `lost_scans` and `recover_scans` >= 1, the
/// fractions in [0, 1], the RMS gates, the stillness thresholds and
/// `lost_timeout_s` > 0, `still_motion_samples` >= 1, and the recover gates at
/// least as strict as the lost gates; the `init_*` search keys (Step 4b): the
/// gates, steps, voxels and resolution > 0, the counts >= 1,
/// `init_max_refinements` >= `init_refine_candidates`, `init_uniqueness_ratio`
/// >= 1, `init_fine_voxel` <= `init_coarse_voxel`, the information thresholds
/// >= 0. With `mode` Localization also: a
/// non-empty `localization.map` and the IMU and the LiDAR on. A mapping start
/// needs no map. Run it after the command-line overrides, as
/// validateDeskewTranslation().
/// \throws std::runtime_error naming the key (`localization.<key>`).
void validateLocalization(const SlamConfiguration &config);

/// Parses `x,y,z,heading` (four finite numbers, m and rad, no spaces) of the
/// `--initial-pose` option; nullopt for anything else.
std::optional<InitialPose> parseInitialPose(std::string_view text);

/// What the localization options of the command lines (`mslam`, `bench_slam`)
/// say; every member is optional.
struct LocalizationOverrides {
  std::optional<SlamMode> mode;            ///< --mode
  std::optional<std::string> map;          ///< --map: implies localization
  std::optional<InitialPose> initial_pose; ///< --initial-pose
};

/// A setting that did not come from the config file.
struct ConfigOverride {
  std::string key;   ///< dotted: "slam.strategy"
  Json::Value value; ///< of the type the file would have
  std::string from;  ///< "command line"
  bool operator==(const ConfigOverride &) const = default;
};

/// Applies @p overrides to @p config, then runs validateLocalization(). `--map`
/// implies the localization mode and replaces `localization.map` (the path is
/// kept as typed: relative to the working directory); `--map` with `--mode
/// mapping` is a contradiction; `--initial-pose` needs a localization start.
/// \return What it set, from the command line (`--map` sets `slam.mode` and
/// `localization.map`).
/// \throws std::runtime_error, with the option named in the message.
std::vector<ConfigOverride>
applyLocalizationOverrides(SlamConfiguration &config,
                           const LocalizationOverrides &overrides);

} // namespace mslam
