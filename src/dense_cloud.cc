// Dense point cloud from a recording and a trajectory. No SLAM runs.
//
// The cloud is written as it goes, so it is never held in memory; a failed run
// leaves no output file. The exact semantics are in mslam/slam/DenseCloud.hh
// and Trajectory.hh.
//
// Synopsis: usage() below. Options and output: readme, "Dense point cloud from
// a trajectory".
#include "mslam/config/JsonConfig.hh"
#include "mslam/slam/DenseCloud.hh"
#include "mslam/slam/DenseCloudExport.hh"
#include "mslam/slam/MapProvenance.hh"
#include "mslam/slam/PointCloudIO.hh"
#include "mslam/slam/run/RunFolder.hh"
#include "mslam/utils/CommandLine.hh"

#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <vector>

namespace {

int usage(const char *program) {
  std::fprintf(
      stderr,
      "usage: %s -c <mslam config.jsonc> -t <trajectory> -o <out.ply> "
      "[--voxel <m>] [--min-distance <m>] [--max-distance <m>] "
      "[--min-intensity <v>] [--every <n>] [--no-deskew] "
      "[--deskew-translation <on|off>] [--max-time-diff <ms>] "
      "<recording.pbscan>\n"
      "       %s <run folder> [<recording.pbscan>] -o <out.ply> [options]\n"
      "  With a folder saved by --save-run, the config, its overrides, the "
      "trajectory and the recording are the run's (give the recording if it "
      "moved, or for a live run); -c, -t, --no-deskew and "
      "--deskew-translation are refused.\n"
      "  Writes every scan of the recording that has a pose in the trajectory "
      "as one dense cloud (map frame, binary PLY), deskewed and filtered as "
      "the SLAM pipeline does. No SLAM runs.\n"
      "  -c              config of the SLAM run that produced the trajectory "
      "(IMU, deskew, points_per_second, min distance and intensity)\n"
      "  -t              trajectory: the CSV of bench_slam --trajectory "
      "(columns timestamp_ns,x,y,z,roll,pitch,yaw by name, keyed by the scan's "
      "first point, exact match) or a TUM file (bench_slam --tum, mslam -t; "
      "keyed by the scan's last point, needs preprocessor.points_per_second)\n"
      "  -o              output PLY (x y z intensity floats)\n"
      "  --voxel         keep the first point of each voxel of this size over "
      "the whole cloud (default 0: every point)\n"
      "  --min-distance  overrides preprocessor.min_distance_to_center\n"
      "  --max-distance  drop points farther than this from the sensor "
      "(default 0: off)\n"
      "  --min-intensity overrides preprocessor.min_intensity\n"
      "  --every         use every n-th scan that has a pose (default 1)\n"
      "  --no-deskew     use the points as recorded\n"
      "  --deskew-translation  also remove the translation over the scan, "
      "with the velocity taken from the trajectory (default: "
      "preprocessor.deskew_translation of the config, which is on unless the "
      "key says false, whenever deskew, imu and points_per_second allow it); "
      "needs deskew, imu and points_per_second\n"
      "  --max-time-diff  TUM only: a row also matches a scan end up to this "
      "many ms away, nearest unused row (default 1)\n",
      program, program);
  return 1;
}

struct Arguments {
  std::string config_path;
  std::string trajectory_path;
  std::string output_path;
  std::optional<std::string> recording_path;
  std::optional<std::string> run_folder;
  std::optional<float> voxel;
  std::optional<float> min_distance;
  std::optional<float> max_distance;
  std::optional<float> min_intensity;
  std::optional<unsigned int> every;
  bool no_deskew = false;
  std::optional<bool> deskew_translation;
  std::optional<double> max_time_diff_ms;
};

/// cli::parseNumber() with the messages of this tool; a floating-point value
/// must be finite.
template <typename T>
std::optional<T> parseValue(std::string_view option, std::string_view text) {
  const std::optional<T> value = mslam::cli::parseNumber<T>(text);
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

/// The options that take a value (--no-deskew is the only one that does not).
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
                 Arguments &arguments) {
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
    arguments.deskew_translation = mslam::cli::parseOnOff(text);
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
bool checkRunArguments(const Arguments &arguments) {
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
bool checkArguments(const Arguments &arguments) {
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
  } else if (!(require(!arguments.config_path.empty(), "-c <config>") &&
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

// Returns false (after the caller prints the usage) on a malformed command
// line. Options may appear anywhere.
bool parseArguments(int argc, char **argv, Arguments &arguments) {
  mslam::cli::Arguments command_line(argc, argv);
  while (command_line.next()) {
    const std::string_view argument = command_line.current();
    if (argument == "--no-deskew") {
      arguments.no_deskew = true;
    } else if (command_line.isOption()) {
      if (std::ranges::find(k_value_options, argument) ==
          k_value_options.end()) {
        std::fprintf(stderr, "error: unknown option %s\n",
                     command_line.current());
        return false;
      }
      const char *value = command_line.requiredValue();
      if (value == nullptr || !applyOption(argument, value, arguments)) {
        return false;
      }
    } else if (isDirectory(argument)) {
      if (arguments.run_folder) {
        std::fprintf(stderr, "error: only one run folder is accepted\n");
        return false;
      }
      arguments.run_folder = argument;
    } else if (arguments.recording_path) {
      std::fprintf(stderr, "error: only one recording is accepted\n");
      return false;
    } else {
      arguments.recording_path = argument;
    }
  }
  return checkArguments(arguments);
}

void requireFile(const std::string &path, const char *what) {
  if (!std::filesystem::is_regular_file(path)) {
    throw std::runtime_error(std::string(what) + " not found: " + path);
  }
}

// What the PLY header says about this cloud (see MapProvenance.hh): the
// settings that shaped its points, under the same keys a mapping run uses, and
// the dense cloud's own.
std::vector<std::string>
denseCloudProvenance(const Arguments &arguments,
                     const mslam::DenseCloudParameters &parameters) {
  using mslam::provenanceFloat;
  using mslam::provenanceInteger;
  using mslam::provenanceLine;
  const auto flag = [](bool value) { return value ? "true" : "false"; };
  return {
      provenanceLine("format_version",
                     provenanceInteger(mslam::kMapProvenanceVersion)),
      provenanceLine("source", "dense_cloud"),
      provenanceLine("preprocessor.min_distance_to_center",
                     provenanceFloat(parameters.min_distance)),
      provenanceLine("preprocessor.min_intensity",
                     provenanceFloat(parameters.min_intensity)),
      provenanceLine("preprocessor.points_per_second",
                     provenanceInteger(parameters.points_per_second)),
      provenanceLine("preprocessor.deskew", flag(parameters.deskew)),
      provenanceLine("preprocessor.deskew_translation",
                     flag(parameters.deskew_translation)),
      provenanceLine("dense.deskew_mode",
                     mslam::toString(parameters.deskewMode())),
      provenanceLine("dense.voxel", provenanceFloat(parameters.voxel_size)),
      provenanceLine("dense.max_distance",
                     provenanceFloat(parameters.max_distance)),
      provenanceLine("dense.every", provenanceInteger(parameters.every)),
      provenanceLine("trajectory", arguments.trajectory_path),
      provenanceLine("recording", *arguments.recording_path),
      provenanceLine("config", arguments.config_path),
  };
}

/// The run's inputs exist and are of a kind that can be read; checked before
/// anything is loaded.
void checkInputs(const Arguments &arguments) {
  const std::string &recording = *arguments.recording_path;
  if (std::filesystem::path(recording).extension() != ".pbscan") {
    throw std::runtime_error("unsupported recording " + recording +
                             " (expected .pbscan)");
  }
  requireFile(recording, "recording");
  requireFile(arguments.config_path, "config");
  requireFile(arguments.trajectory_path, "trajectory");
}

/// The config file with the command line's deskew switches applied.
mslam::SlamConfiguration loadConfiguration(const Arguments &arguments) {
  auto config = mslam::loadConfig(arguments.config_path);
  if (arguments.no_deskew) {
    // No deskew at all: the translation cannot be on either.
    if (arguments.deskew_translation.value_or(false)) {
      throw std::runtime_error(
          "--deskew-translation on needs the deskew, but --no-deskew is given");
    }
    config.preprocessor.deskew = false;
    config.preprocessor.deskew_translation = false;
  }
  if (arguments.deskew_translation.has_value()) {
    config.preprocessor.deskew_translation = *arguments.deskew_translation;
    try {
      mslam::validateDeskewTranslation(config);
    } catch (const std::exception &error) {
      throw std::runtime_error(std::string("--deskew-translation: ") +
                               error.what());
    }
  }
  return config;
}

/// The SLAM run's preprocessing with the overrides and the export's own
/// settings of the command line.
mslam::DenseCloudParameters
exportParameters(const Arguments &arguments,
                 const mslam::SlamConfiguration &config) {
  auto parameters = mslam::DenseCloudParameters::fromConfig(config);
  if (arguments.max_time_diff_ms.has_value()) {
    parameters.max_time_diff_ns = static_cast<std::uint64_t>(
        std::llround(*arguments.max_time_diff_ms * 1e6));
  }
  if (arguments.min_distance) {
    parameters.min_distance = *arguments.min_distance;
  }
  if (arguments.min_intensity) {
    parameters.min_intensity = *arguments.min_intensity;
  }
  parameters.max_distance = arguments.max_distance.value_or(0.0F);
  parameters.voxel_size = arguments.voxel.value_or(0.0F);
  parameters.every = arguments.every.value_or(1U);
  return parameters;
}

/// Loads the trajectory, warning when it was made with another deskew mode.
mslam::Trajectory
loadRunTrajectory(const Arguments &arguments,
                  const mslam::DenseCloudParameters &parameters) {
  auto trajectory = mslam::loadTrajectory(arguments.trajectory_path);
  if (trajectory.size() == 0) {
    throw std::runtime_error("trajectory has no rows: " +
                             arguments.trajectory_path);
  }
  if (const auto warning =
          mslam::trajectoryModeWarning(trajectory, parameters.deskewMode())) {
    std::fprintf(stderr, "warning: %s\n", warning->c_str());
  }
  return trajectory;
}

std::string noScanHasAPose(const Arguments &arguments,
                           mslam::TrajectoryStamp stamp) {
  return "no scan of " + *arguments.recording_path + " has a pose in " +
         arguments.trajectory_path +
         (stamp == mslam::TrajectoryStamp::ScanEnd
              ? " (the scan end is matched to the row's time within "
                "--max-time-diff; is it the trajectory of this recording, "
                "and the config's preprocessor.points_per_second the one "
                "of that run?)"
              : " (timestamps are matched exactly; is it the trajectory of "
                "this recording?)");
}

/// What the export wrote.
struct Export {
  mslam::DenseCloudExportResult result;
  std::uintmax_t bytes = 0;
  double seconds = 0.0;
};

/// Writes the cloud. Leaves no output file when it fails or when no scan has a
/// pose.
Export writeCloud(const Arguments &arguments,
                  const mslam::Trajectory &trajectory,
                  const mslam::DenseCloudParameters &parameters,
                  const std::shared_ptr<spdlog::logger> &logger) {
  const auto start = std::chrono::steady_clock::now();
  // Opened first, so an unwritable path fails before the recording is read.
  mslam::PlyPointCloudWriter writer(
      arguments.output_path, denseCloudProvenance(arguments, parameters));
  Export written;
  try {
    written.result = mslam::exportDenseCloud(
        *arguments.recording_path, trajectory, parameters, writer, logger);
    if (written.result.stats.scans_with_pose == 0) {
      throw std::runtime_error(noScanHasAPose(arguments, trajectory.stamp()));
    }
  } catch (...) {
    // Do not leave a cloud that is not the one asked for.
    std::error_code ignored;
    std::filesystem::remove(arguments.output_path, ignored);
    throw;
  }
  written.bytes = writer.finish();
  written.seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
          .count();
  return written;
}

void printSummary(const Arguments &arguments, const Export &written,
                  mslam::TrajectoryStamp stamp,
                  const mslam::DenseCloudParameters &parameters) {
  const auto &result = written.result;
  if (result.unmatched_rows > 0) {
    std::fprintf(stderr,
                 "warning: %zu of %zu trajectory rows match no scan of the "
                 "recording\n",
                 result.unmatched_rows, result.trajectory_rows);
  }
  const auto &stats = result.stats;
  std::printf("scans: recording=%zu with_pose=%zu used=%zu deskewed=%zu | "
              "trajectory rows=%zu unmatched=%zu\n",
              stats.scans, stats.scans_with_pose, stats.scans_used,
              stats.scans_deskewed, result.trajectory_rows,
              result.unmatched_rows);
  if (stamp == mslam::TrajectoryStamp::ScanEnd) {
    std::printf("match: scan end exact=%zu near=%zu unmatched=%zu (max time "
                "diff %.3f ms)\n",
                stats.matched_exact, stats.matched_near, result.unmatched_rows,
                static_cast<double>(parameters.max_time_diff_ns) * 1e-6);
  } else {
    std::printf("match: scan start exact=%zu near=%zu unmatched=%zu\n",
                stats.matched_exact, stats.matched_near, result.unmatched_rows);
  }
  std::printf("deskew: translation=%s translated=%zu rotation_only=%zu "
              "velocity_clamps=%zu\n",
              parameters.deskew && parameters.deskew_translation ? "on" : "off",
              stats.scans_translated, stats.scans_rotation_only,
              stats.velocity_clamps);
  std::printf("imu sync: scans=%zu uncovered=%zu splits=%zu stale_dropped=%zu "
              "overflow_dropped=%zu\n",
              result.sync.scans, result.sync.scans_uncovered,
              result.sync.splits, result.sync.stale_dropped,
              result.sync.overflow_dropped);
  std::printf("points: read=%zu kept=%zu\n", stats.points_read,
              stats.points_kept);
  std::printf("out: %s size=%ju bytes (%.1f s)\n",
              arguments.output_path.c_str(), written.bytes, written.seconds);
}

/// The inputs a run folder stands for, put into @p arguments, and the run's
/// configuration. The recording is checked against the run's hash.
mslam::SlamConfiguration openRunFolder(Arguments &arguments) {
  const std::filesystem::path folder = *arguments.run_folder;
  const mslam::RunInfo info = mslam::openRun(folder);
  auto config = mslam::loadRunConfiguration(folder, info);
  arguments.config_path = (folder / "config.jsonc").string();
  arguments.trajectory_path = (folder / "trajectory.tum").string();
  if (!arguments.recording_path) {
    if (info.source.live) {
      throw std::runtime_error("the run was live: give its recording after "
                               "the run folder");
    }
    if (!std::filesystem::is_regular_file(info.source.name)) {
      throw std::runtime_error("recording not found: " + info.source.name +
                               " (if it moved, give its path after the run "
                               "folder)");
    }
    arguments.recording_path = info.source.name;
  }
  checkInputs(arguments);
  if (!mslam::checkRecording(info, *arguments.recording_path)) {
    std::fprintf(stderr,
                 "warning: the run was live, so %s is not checked against it\n",
                 arguments.recording_path->c_str());
  }
  return config;
}

int run(Arguments arguments) {
  // Everything that can fail cheaply fails before the recording is read.
  mslam::SlamConfiguration config;
  if (arguments.run_folder) {
    config = openRunFolder(arguments);
  } else {
    checkInputs(arguments);
    config = loadConfiguration(arguments);
  }
  const auto parameters = exportParameters(arguments, config);
  const auto trajectory = loadRunTrajectory(arguments, parameters);

  auto logger = spdlog::stderr_color_mt("dense_cloud");
  logger->set_level(spdlog::level::warn);

  const Export written = writeCloud(arguments, trajectory, parameters, logger);
  printSummary(arguments, written, trajectory.stamp(), parameters);
  return 0;
}

} // namespace

int main(int argc, char **argv) {
  Arguments arguments;
  if (!parseArguments(argc, argv, arguments)) {
    return usage(argv[0]);
  }
  try {
    // Before anything is opened.
    mslam::refuseToOverwriteRunFile(arguments.output_path);
    return run(arguments);
  } catch (const std::exception &error) {
    std::fprintf(stderr, "error: %s\n", error.what());
    return 1;
  }
}
