#include "mslam/slam/dense/DenseCloudInputs.hh"

#include "mslam/config/JsonConfig.hh"
#include "mslam/slam/run/RunFolder.hh"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <stdexcept>
#include <string>

namespace mslam {

namespace {

void requireFile(const std::string &path, const char *what) {
  if (!std::filesystem::is_regular_file(path)) {
    throw std::runtime_error(std::string(what) + " not found: " + path);
  }
}

/// The run's inputs exist and are of a kind that can be read; checked before
/// anything is loaded.
void checkInputs(const DenseCloudArguments &arguments) {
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
SlamConfiguration loadConfiguration(const DenseCloudArguments &arguments) {
  auto config = loadConfig(arguments.config_path);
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
      validateDeskewTranslation(config);
    } catch (const std::exception &error) {
      throw std::runtime_error(std::string("--deskew-translation: ") +
                               error.what());
    }
  }
  return config;
}

/// The SLAM run's preprocessing with the overrides and the export's own
/// settings of the command line.
DenseCloudParameters exportParameters(const DenseCloudArguments &arguments,
                                      const SlamConfiguration &config) {
  auto parameters = DenseCloudParameters::fromConfig(config);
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
Trajectory loadRunTrajectory(const DenseCloudArguments &arguments,
                             const DenseCloudParameters &parameters) {
  auto trajectory = loadTrajectory(arguments.trajectory_path);
  if (trajectory.size() == 0) {
    throw std::runtime_error("trajectory has no rows: " +
                             arguments.trajectory_path);
  }
  if (const auto warning =
          trajectoryModeWarning(trajectory, parameters.deskewMode())) {
    std::fprintf(stderr, "warning: %s\n", warning->c_str());
  }
  return trajectory;
}

/// The inputs a run folder stands for, put into @p arguments, and the run's
/// configuration. A recording given wins over the folder's own, and is checked
/// against the run's hash.
SlamConfiguration openRunFolder(DenseCloudArguments &arguments) {
  const std::filesystem::path folder = *arguments.run_folder;
  const RunInfo info = openRun(folder);
  auto config = loadRunConfiguration(folder, info);
  arguments.config_path = (folder / "config.jsonc").string();
  arguments.trajectory_path = (folder / "trajectory.tum").string();
  const std::filesystem::path own = folder / kRunRecordingFile;
  const bool use_own =
      !arguments.recording_path && std::filesystem::is_regular_file(own);
  if (use_own) {
    arguments.recording_path = own.string();
  } else if (!arguments.recording_path) {
    if (info.source.live) {
      throw std::runtime_error(
          "the run's raw data was not stored: give its recording after the "
          "run folder");
    }
    if (!std::filesystem::is_regular_file(info.source.name)) {
      throw std::runtime_error("recording not found: " + info.source.name +
                               " (if it moved, give its path after the run "
                               "folder)");
    }
    arguments.recording_path = info.source.name;
  }
  checkInputs(arguments);
  if (!use_own && !checkRecording(info, *arguments.recording_path)) {
    std::fprintf(stderr,
                 "warning: the run was live, so %s is not checked against it\n",
                 arguments.recording_path->c_str());
  }
  return config;
}

} // namespace

DenseCloudInputs loadDenseCloudInputs(DenseCloudArguments &arguments) {
  SlamConfiguration config;
  if (arguments.run_folder) {
    config = openRunFolder(arguments);
  } else {
    checkInputs(arguments);
    config = loadConfiguration(arguments);
  }
  DenseCloudInputs inputs;
  inputs.parameters = exportParameters(arguments, config);
  if (arguments.color) {
    if (!config.camera_calibration) {
      throw std::runtime_error(
          "--color needs the block camera_calibration in " +
          arguments.config_path);
    }
    inputs.camera = config.camera_calibration;
  }
  inputs.trajectory = loadRunTrajectory(arguments, inputs.parameters);
  if (inputs.camera && inputs.trajectory.stamp() != TrajectoryStamp::ScanEnd) {
    throw std::runtime_error("--color needs a TUM trajectory, and " +
                             arguments.trajectory_path +
                             " is a CSV, which has no scan ends");
  }
  return inputs;
}

} // namespace mslam
