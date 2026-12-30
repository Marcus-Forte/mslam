#pragma once

// Loads the inputs of the tool `dense_cloud` (src/dense_cloud.cc).

#include "mslam/config/CameraConfig.hh"
#include "mslam/slam/Trajectory.hh"
#include "mslam/slam/dense/DenseCloudArguments.hh"
#include "mslam/slam/dense/DenseCloudParameters.hh"

#include <optional>

namespace mslam {

/// What exportDenseCloud() needs besides the recording.
struct DenseCloudInputs {
  DenseCloudParameters parameters;
  std::optional<CameraCalibration> camera; ///< with `--color`
  Trajectory trajectory;
};

/// Loads what @p arguments name, a saved run or separate files, and checks it
/// before the recording is read. With a run folder the paths of the config,
/// the trajectory and the recording are filled into @p arguments, and the
/// recording is checked against the run's hash. Prints its warnings to stderr.
/// \throws std::runtime_error naming what is missing or does not fit.
DenseCloudInputs loadDenseCloudInputs(DenseCloudArguments &arguments);

} // namespace mslam
