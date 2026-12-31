#include "mslam/slam/dense/DenseCloudArguments.hh"

#include "mslam/utils/CommandLine.hh"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string_view>
#include <system_error>
#include <type_traits>

namespace mslam {

namespace {

/// cli::parseNumber() with the messages of this tool; a floating-point value
/// must be finite.
template <typename T>
std::optional<T> parseValue(std::string_view option, std::string_view text) {
  const std::optional<T> value = cli::parseNumber<T>(text);
  if (!value) {
    std::fprintf(stderr, "error: invalid value '%.*s' for %.*s\n",
                 static_cast<int>(text.size()), text.data(),
                 static_cast<int>(option.size()), option.data());
    return std::nullopt;
  }
  if constexpr (std::is_floating_point_v<T>) {
    if (!std::isfinite(*value)) {
      std::fprintf(stderr, "error: %.*s must be finite\n",
                   static_cast<int>(option.size()), option.data());
      return std::nullopt;
    }
  }
  return value;
}

/// The options that take a value (--no-deskew and --color do not).
constexpr std::array<std::string_view, 10> k_value_options{
    "-c",
    "-t",
    "-o",
    "--voxel",
    "--min-distance",
    "--max-distance",
    "--min-intensity",
    "--every",
    "--deskew-translation",
    "--max-time-diff"};

/// Stores @p text, the value of @p option (one of k_value_options). Reports a
/// bad value and returns false.
bool applyOption(std::string_view option, std::string_view text,
                 DenseCloudArguments &arguments) {
  const auto set_float = [&](std::optional<float> &target) {
    const auto value = parseValue<float>(option, text);
    if (value) {
      target = *value;
    }
    return value.has_value();
  };
  if (option == "-c") {
    arguments.config_path = text;
  } else if (option == "-t") {
    arguments.trajectory_path = text;
  } else if (option == "-o") {
    arguments.output_path = text;
  } else if (option == "--voxel") {
    return set_float(arguments.voxel);
  } else if (option == "--min-distance") {
    return set_float(arguments.min_distance);
  } else if (option == "--max-distance") {
    return set_float(arguments.max_distance);
  } else if (option == "--min-intensity") {
    return set_float(arguments.min_intensity);
  } else if (option == "--every") {
    const auto every = parseValue<unsigned int>(option, text);
    if (!every) {
      return false;
    }
    if (*every < 1) {
      std::fprintf(stderr, "error: --every must be at least 1\n");
      return false;
    }
    arguments.every = *every;
  } else if (option == "--deskew-translation") {
    arguments.deskew_translation = cli::parseOnOff(text);
    if (!arguments.deskew_translation) {
      std::fprintf(stderr, "error: invalid value '%.*s' for %.*s (on|off)\n",
                   static_cast<int>(text.size()), text.data(),
                   static_cast<int>(option.size()), option.data());
      return false;
    }
  } else { // --max-time-diff
    const auto value = parseValue<double>(option, text);
    if (!value) {
      return false;
    }
    if (*value < 0.0) {
      std::fprintf(stderr, "error: --max-time-diff must not be negative\n");
      return false;
    }
    arguments.max_time_diff_ms = *value;
  }
  return true;
}

/// With a run folder these come from the run.
bool checkRunArguments(const DenseCloudArguments &arguments) {
  const auto refuse = [](bool present, const char *option) {
    if (present) {
      std::fprintf(stderr,
                   "error: %s cannot be given with a run folder, which has its "
                   "own\n",
                   option);
    }
    return !present;
  };
  return refuse(!arguments.config_path.empty(), "-c") &&
         refuse(!arguments.trajectory_path.empty(), "-t") &&
         refuse(arguments.no_deskew, "--no-deskew") &&
         refuse(arguments.deskew_translation.has_value(),
                "--deskew-translation");
}

/// The command line is read outside main()'s try: a path that cannot be
/// looked at (a link loop, a name too long) counts as not there.
bool exists(const std::filesystem::path &path) {
  std::error_code error;
  return std::filesystem::exists(path, error);
}
bool isDirectory(const std::filesystem::path &path) {
  std::error_code error;
  return std::filesystem::is_directory(path, error);
}

/// What must hold once every argument is read.
bool checkArguments(const DenseCloudArguments &arguments) {
  const auto require = [](bool present, const char *what) {
    if (!present) {
      std::fprintf(stderr, "error: %s is required\n", what);
    }
    return present;
  };
  if (arguments.run_folder) {
    if (!(checkRunArguments(arguments) &&
          require(!arguments.output_path.empty(), "-o <out.ply>"))) {
      return false;
    }
  } else if (arguments.config_path.empty() &&
             arguments.trajectory_path.empty() && arguments.recording_path &&
             !exists(*arguments.recording_path)) {
    // Neither form of the command: most likely a mistyped run folder.
    std::fprintf(stderr, "error: no such run folder or recording: %s\n",
                 arguments.recording_path->c_str());
    return false;
  } else if (!(require(!arguments.config_path.empty(),
                       "a run folder, or -c <config>,") &&
               require(!arguments.trajectory_path.empty(), "-t <trajectory>") &&
               require(!arguments.output_path.empty(), "-o <out.ply>") &&
               require(arguments.recording_path.has_value(),
                       "the recording"))) {
    return false;
  }
  if (arguments.voxel.has_value() && *arguments.voxel < 0.0F) {
    std::fprintf(stderr, "error: --voxel must not be negative\n");
    return false;
  }
  return true;
}

} // namespace

void printDenseCloudUsage(const char *program) {
  std::fprintf(
      stderr,
      "usage: %s <run folder> [<recording.pbscan>] -o <out.ply> [options]\n"
      "       %s -c <config.jsonc> -t <trajectory> -o <out.ply> [options] "
      "<recording.pbscan>\n"
      "The folder of a saved run has the config, its overrides and the "
      "trajectory.\n"
      "A recording given is used; else the folder's own recording.pbscan (a "
      "live\n"
      "run's raw data), else the one the run was made from. Give it if the "
      "folder\n"
      "has none of a live run, or if it moved.\n"
      "Writes every scan that has a pose as one dense cloud (map frame, binary "
      "PLY).\n"
      "No SLAM runs.\n"
      "\n"
      "Options, with or without a folder:\n"
      "  -o <out.ply>          output (x y z intensity floats)\n"
      "  --voxel <m>           keep the first point of each voxel (default 0: "
      "every point)\n"
      "  --min-distance <m>    overrides preprocessor.min_distance_to_center\n"
      "  --max-distance <m>    drop points farther from the sensor (default 0: "
      "off)\n"
      "  --min-intensity <v>   overrides preprocessor.min_intensity\n"
      "  --every <n>           use every n-th scan that has a pose (default "
      "1)\n"
      "  --max-time-diff <ms>  TUM only: how far a row may be from the scan "
      "end (default 1)\n"
      "  --color               colour the points from the camera frames of the "
      "recording,\n"
      "                        with the config's camera_calibration; points "
      "that no\n"
      "                        frame shows are grey (needs a TUM trajectory)\n"
      "\n"
      "Only without a folder (a run has its own):\n"
      "  -c <config.jsonc>     config of the run that made the trajectory\n"
      "  -t <trajectory>       TUM file, or the CSV of bench_slam "
      "--trajectory\n"
      "  --no-deskew           use the points as recorded\n"
      "  --deskew-translation <on|off>\n"
      "                        also remove the translation over the scan "
      "(default:\n"
      "                        preprocessor.deskew_translation of the "
      "config)\n",
      program, program);
}

std::optional<DenseCloudArguments> parseDenseCloudArguments(int argc,
                                                            char **argv) {
  DenseCloudArguments arguments;
  cli::Arguments command_line(argc, argv);
  while (command_line.next()) {
    const std::string_view argument = command_line.current();
    if (argument == "--no-deskew") {
      arguments.no_deskew = true;
    } else if (argument == "--color") {
      arguments.color = true;
    } else if (command_line.isOption()) {
      if (std::ranges::find(k_value_options, argument) ==
          k_value_options.end()) {
        std::fprintf(stderr, "error: unknown option %s\n",
                     command_line.current());
        return std::nullopt;
      }
      const char *value = command_line.requiredValue();
      if (value == nullptr || !applyOption(argument, value, arguments)) {
        return std::nullopt;
      }
    } else if (isDirectory(argument)) {
      if (arguments.run_folder) {
        std::fprintf(stderr, "error: only one run folder is accepted\n");
        return std::nullopt;
      }
      arguments.run_folder = argument;
    } else if (arguments.recording_path) {
      std::fprintf(stderr, "error: only one recording is accepted\n");
      return std::nullopt;
    } else {
      arguments.recording_path = argument;
    }
  }
  if (!checkArguments(arguments)) {
    return std::nullopt;
  }
  return arguments;
}

} // namespace mslam
