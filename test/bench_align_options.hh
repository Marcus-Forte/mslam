#pragma once

// bench_align's command line. The options are described in the readme (see
// bench_align.cc).

#include "mslam/config/ConfigChecks.hh"
#include "mslam/config/Configuration.hh"
#include "mslam/config/Options.hh"
#include "mslam/utils/CommandLine.hh"

#include <cmath>
#include <cstdio>
#include <exception>
#include <optional>
#include <spdlog/common.h>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace mslam::bench {

/// --grid and what it sweeps.
struct GridOptions {
  bool enabled = false;
  std::string label = "pair";
  std::optional<std::vector<double>> reference; ///< x, y, z, rx, ry, rz
  std::optional<InitialPose> center;            ///< default: the hint
  std::vector<double> positions{0.0, 0.25, 0.5, 1.0, 2.0};
  std::vector<double> directions{0.0, 90.0, 180.0, 270.0};
  std::vector<double> headings{0.0, 15.0, 30.0, 60.0, 90.0, 180.0};
};

struct AlignOptions {
  std::string config_path;
  std::string map_path;
  std::string recording;
  std::optional<unsigned> first_scans;
  std::optional<InitialPose> hint;
  std::optional<double> position_sigma;
  std::optional<double> heading_sigma;
  std::optional<InitialPose> truth;
  std::optional<unsigned> threads;
  unsigned repeats = 1;
  std::optional<spdlog::level::level_enum> log_level;
  std::vector<std::pair<std::string, double>> overrides; ///< --set
  std::optional<int> fine_radius;
  std::string loss_name;
  double loss_scale = 0.05;
  bool preprocess = false;
  GridOptions grid;
};

inline int usage(const char *program) {
  std::fprintf(
      stderr,
      "usage: %s -c config.jsonc --map map.ply [--first-scans n] "
      "[--hint x,y,z,heading] [--position-sigma m] [--heading-sigma rad] "
      "[--truth x,y,z,heading] [--threads n] [--repeats n] "
      "[--log-level level] [--set key=value]... [--fine-radius n] "
      "[--loss huber|cauchy --loss-scale m] [--preprocess] "
      "[--grid --label name [--reference x,y,z,rx,ry,rz] "
      "[--center x,y,z,heading] [--grid-positions m,..] "
      "[--grid-directions deg,..] [--grid-headings deg,..]] "
      "recording.pbscan\n"
      "  Aligns the first scans of the recording against the map from a hint "
      "(InitialAligner) and prints the result.\n"
      "  The hint, the sigmas, the number of scans and the threads default to "
      "localization.* and slam.num_threads of the config.\n",
      program);
  return 1;
}

inline std::optional<double> parseFinite(std::string_view text) {
  const auto number = cli::parseNumber<double>(text);
  return number && std::isfinite(*number) ? number : std::nullopt;
}

/// Whether @p option takes a text of which a missing one is only answered with
/// the usage.
inline bool isTextOption(std::string_view option) {
  return option == "-c" || option == "--config" || option == "--map" ||
         option == "--label" || option == "--log-level" || option == "--loss" ||
         option == "--loss-scale";
}

/// One of the isTextOption() options. False, after reporting a bad value, for
/// the usage.
inline bool applyTextOption(std::string_view option, const char *value,
                            AlignOptions &options) {
  if (option == "--map") {
    options.map_path = value;
  } else if (option == "--label") {
    options.grid.label = value;
  } else if (option == "--log-level") {
    try {
      options.log_level = parseLogLevel(value);
    } catch (const std::exception &) {
      std::fprintf(stderr, "error: invalid --log-level %s\n", value);
      return false;
    }
  } else if (option == "--loss") {
    options.loss_name = value;
    if (options.loss_name != "huber" && options.loss_name != "cauchy" &&
        options.loss_name != "none") {
      std::fprintf(stderr, "error: --loss is huber, cauchy or none\n");
      return false;
    }
  } else if (option == "--loss-scale") {
    const auto scale = parseFinite(value);
    if (!scale || !(*scale > 0.0)) {
      std::fprintf(stderr, "error: invalid --loss-scale\n");
      return false;
    }
    options.loss_scale = *scale;
  } else {
    options.config_path = value;
  }
  return true;
}

/// The poses, the reference and the grid's axes; an empty @p text is a missing
/// value. False, after reporting a bad value, and for any other option.
inline bool applyPoseOption(std::string_view option, std::string_view text,
                            AlignOptions &options) {
  const auto name = static_cast<int>(option.size());
  if (option == "--hint" || option == "--truth") {
    const auto pose = parseInitialPose(text);
    if (!pose) {
      std::fprintf(stderr,
                   "error: invalid %.*s: expected four finite numbers "
                   "x,y,z,heading\n",
                   name, option.data());
      return false;
    }
    (option == "--hint" ? options.hint : options.truth) = pose;
  } else if (option == "--reference") {
    auto list = cli::parseNumberList(text);
    if (list.size() != 6) {
      std::fprintf(stderr, "error: --reference expects x,y,z,rx,ry,rz\n");
      return false;
    }
    options.grid.reference = std::move(list);
  } else if (option == "--center") {
    options.grid.center = parseInitialPose(text);
    if (!options.grid.center) {
      std::fprintf(stderr, "error: invalid --center\n");
      return false;
    }
  } else if (option == "--grid-positions" || option == "--grid-directions" ||
             option == "--grid-headings") {
    auto list = cli::parseNumberList(text);
    if (list.empty()) {
      std::fprintf(stderr, "error: invalid %.*s\n", name, option.data());
      return false;
    }
    (option == "--grid-positions"    ? options.grid.positions
     : option == "--grid-directions" ? options.grid.directions
                                     : options.grid.headings) = std::move(list);
  } else {
    return false; // unknown: the usage alone
  }
  return true;
}

/// The numbers; an empty @p text is a missing value. Other options go on to
/// applyPoseOption().
inline bool applyNumberOption(std::string_view option, std::string_view text,
                              AlignOptions &options) {
  const auto name = static_cast<int>(option.size());
  if (option == "--first-scans" || option == "--threads" ||
      option == "--repeats") {
    const auto count = cli::parseNumber<unsigned>(text);
    if (!count) {
      std::fprintf(stderr, "error: invalid %.*s\n", name, option.data());
      return false;
    }
    if (option == "--first-scans") {
      options.first_scans = *count;
    } else if (option == "--threads") {
      options.threads = *count;
    } else {
      options.repeats = *count;
    }
  } else if (option == "--position-sigma" || option == "--heading-sigma") {
    const auto sigma = parseFinite(text);
    if (!sigma || *sigma < 0.0) {
      std::fprintf(stderr, "error: invalid %.*s: expected a number >= 0\n",
                   name, option.data());
      return false;
    }
    (option == "--position-sigma" ? options.position_sigma
                                  : options.heading_sigma) = sigma;
  } else if (option == "--set") {
    const auto eq = text.find('=');
    const auto value = eq == std::string_view::npos
                           ? std::nullopt
                           : parseFinite(text.substr(eq + 1));
    if (!value) {
      std::fprintf(stderr, "error: --set expects key=number\n");
      return false;
    }
    options.overrides.emplace_back(text.substr(0, eq), *value);
  } else if (option == "--fine-radius") {
    const auto radius = cli::parseNumber<unsigned>(text);
    if (!radius || *radius > 8) {
      std::fprintf(stderr, "error: --fine-radius expects 0 to 8\n");
      return false;
    }
    options.fine_radius = static_cast<int>(*radius);
  } else {
    return applyPoseOption(option, text, options);
  }
  return true;
}

/// nullopt on a malformed command line.
inline std::optional<AlignOptions> parseOptions(int argc, char **argv) {
  AlignOptions options;
  cli::Arguments arguments(argc, argv);
  while (arguments.next()) {
    const std::string_view argument = arguments.current();
    if (argument == "--preprocess") {
      options.preprocess = true;
    } else if (argument == "--grid") {
      options.grid.enabled = true;
    } else if (arguments.isOption()) {
      const char *value = arguments.value();
      const bool applied =
          isTextOption(argument)
              ? value != nullptr && applyTextOption(argument, value, options)
              : applyNumberOption(argument, value ? value : "", options);
      if (!applied) {
        return std::nullopt;
      }
    } else if (options.recording.empty()) {
      options.recording = argument;
    } else {
      return std::nullopt;
    }
  }
  if (options.config_path.empty() || options.map_path.empty() ||
      options.recording.empty() || options.repeats < 1) {
    return std::nullopt;
  }
  return options;
}

} // namespace mslam::bench
