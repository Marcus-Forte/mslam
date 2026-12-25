#pragma once

// bench_slam's command line and the configuration it asks for. The options are
// described in the readme (see bench_slam.cc).

#include "PipelineReplay.hh"
#include "mslam/config/JsonConfig.hh"
#include "mslam/utils/CommandLine.hh"

#include <spdlog/spdlog.h>

#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace mslam::bench {

struct ModeSwitch {
  std::size_t scan = 0; ///< 1-based processed scan the switch comes before
  SlamMode mode = SlamMode::Mapping;
};

struct SaveAt {
  std::size_t scan = 0; ///< 1-based processed scan the save comes before
  std::string folder;
};

/// Parses `<scan>=<value>[,...]` into Items {scan, value}; @p parse gives the
/// value, or nullopt. nullopt when malformed or the scans are not from 1 and
/// strictly increasing.
template <typename Item, typename Parse>
std::optional<std::vector<Item>> parseAtScans(std::string_view text,
                                              const Parse &parse) {
  std::vector<Item> out;
  while (!text.empty()) {
    const auto comma = text.find(',');
    const std::string_view item = text.substr(0, comma);
    text = comma == std::string_view::npos ? std::string_view{}
                                           : text.substr(comma + 1);
    const auto eq = item.find('=');
    if (eq == std::string_view::npos) {
      return std::nullopt;
    }
    const auto scan = cli::parseNumber<std::size_t>(item.substr(0, eq));
    if (!scan || *scan == 0) {
      return std::nullopt;
    }
    auto value = parse(item.substr(eq + 1));
    if (!value || (!out.empty() && *scan <= out.back().scan)) {
      return std::nullopt;
    }
    out.push_back({*scan, std::move(*value)});
  }
  if (out.empty()) {
    return std::nullopt;
  }
  return out;
}

/// Parses `400=localization,800=mapping`.
inline std::optional<std::vector<ModeSwitch>>
parseSwitches(std::string_view text) {
  return parseAtScans<ModeSwitch>(text, [](std::string_view mode) {
    return parseSlamMode(std::string(mode));
  });
}

/// Parses `400=runs/a,800=runs/b`; a folder name has no comma.
inline std::optional<std::vector<SaveAt>> parseSaves(std::string_view text) {
  return parseAtScans<SaveAt>(text, [](std::string_view folder) {
    return folder.empty() ? std::nullopt : std::optional<std::string>(folder);
  });
}

struct SlamBenchOptions {
  std::string config_path;
  std::string recording_path;
  int repeats = 3;
  std::optional<std::string> save_map_path;
  std::optional<std::string> trajectory_path;
  std::optional<std::string> tum_path;
  std::optional<std::string> save_run_path;
  std::optional<ImuFusion> imu_fusion;
  std::optional<RegistrationMetric> metric;
  std::optional<bool> deskew_translation;
  std::optional<unsigned> num_threads;
  std::optional<SlamStrategy> strategy;
  std::vector<ModeSwitch> switches;
  std::vector<SaveAt> saves;
  LocalizationOverrides localization;
  std::optional<spdlog::level::level_enum> log_level;
};

inline int usage(const char *program) {
  std::fprintf(stderr,
               "usage: %s config.jsonc recording.pbscan [repeats] "
               "[--save-map out.ply] [--save-run folder] "
               "[--imu-fusion preintegration_factor|dead_reckoning] "
               "[--metric point_to_plane|point_to_point] "
               "[--deskew-translation on|off] "
               "[--trajectory out.csv] [--tum out.tum] [--threads n] "
               "[--strategy odometry|pose_graph] "
               "[--mode mapping|localization] [--map map.ply] "
               "[--initial-pose x,y,z,heading] "
               "[--switch scan=mode[,scan=mode...]] "
               "[--save-run-at scan=folder[,scan=folder...]] "
               "[--log-level level]\n"
               "  --save-map writes the final map (all published increments) "
               "of the last run\n"
               "  --save-run saves the last run as one new folder: config, "
               "trajectory, map, keyframes and run.json\n"
               "  --imu-fusion overrides slam.imu_fusion of the config\n"
               "  --metric overrides slam.registration_metric of the config\n"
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
               "  --map is the map (PLY, or a saved run folder) to localize "
               "in; overrides localization.map and implies --mode "
               "localization\n"
               "  --initial-pose x,y,z,heading (m, rad, map frame) overrides "
               "localization.initial_pose; needs a localization start\n"
               "  --switch 400=localization,800=mapping switches the mode "
               "before the given (1-based) processed scans; a refused switch "
               "is printed and the run goes on\n"
               "  --save-run-at 400=a,800=b saves the run into a new folder "
               "before the given (1-based) processed scans, while the replay "
               "goes on (last run)\n"
               "  --log-level trace|debug|info|warning|error shows the log "
               "(default: off)\n",
               program);
  return 1;
}

/// Reports `error: invalid <option> <value>` and returns false.
inline bool invalidValue(std::string_view option, const char *value) {
  std::fprintf(stderr, "error: invalid %.*s %s\n",
               static_cast<int>(option.size()), option.data(), value);
  return false;
}

/// The options that override the configuration. False for an option that is
/// none of them, or (reported) for a bad value.
inline bool applyOverride(std::string_view option, const char *value,
                          SlamBenchOptions &options) {
  if (option == "--imu-fusion") {
    for (const auto fusion :
         {ImuFusion::PreintegrationFactor, ImuFusion::DeadReckoning}) {
      if (value == toString(fusion)) {
        options.imu_fusion = fusion;
        return true;
      }
    }
  } else if (option == "--metric") {
    options.metric = parseRegistrationMetric(value);
    if (options.metric) {
      return true;
    }
  } else if (option == "--deskew-translation") {
    options.deskew_translation = cli::parseOnOff(value);
    if (options.deskew_translation) {
      return true;
    }
  } else if (option == "--threads") {
    options.num_threads = cli::parseNumber<unsigned>(value);
    if (options.num_threads) {
      return true;
    }
  } else if (option == "--strategy") {
    options.strategy = parseSlamStrategy(value);
    if (options.strategy) {
      return true;
    }
  } else if (option == "--mode") {
    options.localization.mode = parseSlamMode(value);
    if (options.localization.mode) {
      return true;
    }
  } else if (option == "--map") {
    options.localization.map = value;
    return true;
  } else if (option == "--initial-pose") {
    options.localization.initial_pose = parseInitialPose(value);
    if (!options.localization.initial_pose) {
      std::fprintf(stderr,
                   "error: invalid --initial-pose %s: expected four finite "
                   "numbers x,y,z,heading\n",
                   value);
      return false;
    }
    return true;
  } else {
    return false; // unknown: the usage alone
  }
  return invalidValue(option, value);
}

/// One option with its value: what the run writes, switches and logs, else an
/// override. False, after reporting a bad value, for the usage.
inline bool applyOption(std::string_view option, const char *value,
                        SlamBenchOptions &options) {
  if (option == "--save-map") {
    options.save_map_path = value;
  } else if (option == "--trajectory") {
    options.trajectory_path = value;
  } else if (option == "--tum") {
    options.tum_path = value;
  } else if (option == "--save-run") {
    options.save_run_path = value;
  } else if (option == "--switch") {
    auto switches = parseSwitches(value);
    if (!switches) {
      std::fprintf(stderr,
                   "error: invalid --switch %s: expected "
                   "<scan>=<mapping|localization>[,...] with 1-based, "
                   "strictly increasing scans\n",
                   value);
      return false;
    }
    options.switches = std::move(*switches);
  } else if (option == "--save-run-at") {
    auto saves = parseSaves(value);
    if (!saves) {
      std::fprintf(stderr,
                   "error: invalid --save-run-at %s: expected "
                   "<scan>=<folder>[,...] with 1-based, strictly increasing "
                   "scans\n",
                   value);
      return false;
    }
    options.saves = std::move(*saves);
  } else if (option == "--log-level") {
    try {
      options.log_level = parseLogLevel(value);
    } catch (const std::exception &) {
      return invalidValue(option, value);
    }
  } else {
    return applyOverride(option, value, options);
  }
  return true;
}

/// nullopt on a malformed command line. Every option takes a value; options
/// may appear anywhere.
inline std::optional<SlamBenchOptions> parseOptions(int argc, char **argv) {
  SlamBenchOptions options;
  std::vector<const char *> positional;
  cli::Arguments arguments(argc, argv);
  while (arguments.next()) {
    if (!arguments.isOption()) {
      positional.push_back(arguments.current());
      continue;
    }
    const std::string_view option = arguments.current();
    const char *value = arguments.value();
    if (value == nullptr || !applyOption(option, value, options)) {
      return std::nullopt;
    }
  }
  if (positional.size() < 2 || positional.size() > 3) {
    return std::nullopt;
  }
  options.config_path = positional[0];
  options.recording_path = positional[1];
  if (positional.size() > 2) {
    const auto repeats = cli::parseNumber<int>(positional[2]);
    if (!repeats || *repeats < 1) {
      std::fprintf(stderr, "error: repeats must be a number from 1, not %s\n",
                   positional[2]);
      return std::nullopt;
    }
    options.repeats = *repeats;
  }
  return options;
}

/// A run's configuration and where it came from.
struct Configured {
  SlamConfiguration config;
  ConfigSource source;
};

/// The config file with the command line's overrides applied and checked.
inline Configured configure(const SlamBenchOptions &options) {
  ConfigSource source{.path = options.config_path,
                      .text = readConfigText(options.config_path),
                      .overrides = {}};
  auto config = parseConfig(
      source.text, std::filesystem::path(options.config_path).parent_path());
  const auto record = [&source](const char *key, Json::Value value) {
    source.overrides.push_back({key, std::move(value), "command line"});
  };
  if (options.imu_fusion) {
    config.parameters.imu_fusion = *options.imu_fusion;
    record("slam.imu_fusion", std::string(toString(*options.imu_fusion)));
  }
  if (options.metric) {
    config.parameters.registration_metric = *options.metric;
    record("slam.registration_metric", std::string(toString(*options.metric)));
  }
  if (options.num_threads) {
    config.parameters.num_threads = *options.num_threads;
    // Signed, as a number read from JSON is.
    record("slam.num_threads", Json::Int64{*options.num_threads});
  }
  if (options.deskew_translation) {
    config.preprocessor.deskew_translation = *options.deskew_translation;
    try {
      validateDeskewTranslation(config);
    } catch (const std::exception &error) {
      throw std::runtime_error(std::string("--deskew-translation: ") +
                               error.what());
    }
    record("preprocessor.deskew_translation", *options.deskew_translation);
  }
  if (options.strategy) {
    config.strategy = *options.strategy;
    record("slam.strategy", std::string(toString(*options.strategy)));
  }
  for (ConfigOverride &set :
       applyLocalizationOverrides(config, options.localization)) {
    source.overrides.push_back(std::move(set));
  }
  return {std::move(config), std::move(source)};
}

} // namespace mslam::bench
