#pragma once

// The command line of the tool `dense_cloud` (src/dense_cloud.cc).

#include <optional>
#include <string>

namespace mslam {

/// The command line of `dense_cloud`. A run folder stands for the config, the
/// trajectory and the recording: loadDenseCloudInputs() fills those in.
struct DenseCloudArguments {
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
  std::optional<std::string> camera_path;
};

/// Prints the synopsis and the options to stderr.
void printDenseCloudUsage(const char *program);

/// Reads the command line; options may appear anywhere. A malformed one is
/// reported on stderr and gives nullopt.
std::optional<DenseCloudArguments> parseDenseCloudArguments(int argc,
                                                            char **argv);

} // namespace mslam
