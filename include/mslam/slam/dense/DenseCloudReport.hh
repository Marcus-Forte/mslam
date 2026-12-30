#pragma once

// What the tool `dense_cloud` (src/dense_cloud.cc) says: the header of its
// file, its errors about an empty cloud and its summary.

#include "mslam/slam/Trajectory.hh"
#include "mslam/slam/dense/CloudColorizer.hh"
#include "mslam/slam/dense/DenseCloudArguments.hh"
#include "mslam/slam/dense/DenseCloudExport.hh"
#include "mslam/slam/dense/DenseCloudInputs.hh"

#include <cstdint>
#include <string>
#include <vector>

namespace mslam {

/// The cloud that was written.
struct WrittenDenseCloud {
  DenseCloudExportResult result;
  std::uintmax_t bytes = 0;
  double seconds = 0.0;
};

/// What the PLY header says about this cloud (see MapProvenance.hh): the
/// settings that shaped its points, under the same keys a mapping run uses, and
/// the dense cloud's own.
std::vector<std::string>
denseCloudProvenance(const DenseCloudArguments &arguments,
                     const DenseCloudInputs &inputs);

/// Why nothing was written: no scan matches a row of the trajectory.
std::string noScanHasAPose(const DenseCloudArguments &arguments,
                           TrajectoryStamp stamp);
/// Why nothing was written: no point got a colour.
std::string noPointHasAColor(const CloudColorizer::Stats &color);

/// Prints the counts of the run to stdout, and to stderr a warning if rows of
/// the trajectory match no scan.
void printDenseCloudSummary(const DenseCloudArguments &arguments,
                            const DenseCloudInputs &inputs,
                            const WrittenDenseCloud &written);

} // namespace mslam
