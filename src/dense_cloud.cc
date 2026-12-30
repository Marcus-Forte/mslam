// Dense point cloud from a recording and a trajectory. No SLAM runs.
//
// The cloud is written as it goes, so it is never held in memory; a failed run
// leaves no output file. This file is the entry point; the parts are in
// mslam/slam/dense/, the exact semantics in DenseCloudBuilder.hh and
// mslam/slam/Trajectory.hh.
//
// Synopsis: printDenseCloudUsage(). Options and output: readme, "Dense point
// cloud from a trajectory".
#include "mslam/slam/PlyIO.hh"
#include "mslam/slam/dense/DenseCloudArguments.hh"
#include "mslam/slam/dense/DenseCloudExport.hh"
#include "mslam/slam/dense/DenseCloudInputs.hh"
#include "mslam/slam/dense/DenseCloudReport.hh"
#include "mslam/slam/run/RunFolder.hh"

#include <spdlog/logger.h>
#include <spdlog/sinks/stdout_color_sinks.h>

#include <chrono>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <system_error>

namespace {

/// Writes the cloud. Leaves no output file when it fails, when no scan has a
/// pose or when no point gets its colour.
mslam::WrittenDenseCloud
writeCloud(const mslam::DenseCloudArguments &arguments,
           const mslam::DenseCloudInputs &inputs,
           const std::shared_ptr<spdlog::logger> &logger) {
  const auto start = std::chrono::steady_clock::now();
  // Opened first, so an unwritable path fails before the recording is read.
  mslam::PlyPointCloudWriter writer(
      arguments.output_path, mslam::denseCloudProvenance(arguments, inputs),
      inputs.camera ? mslam::PlyColors::PerPoint : mslam::PlyColors::None);
  mslam::WrittenDenseCloud written;
  try {
    written.result = mslam::exportDenseCloud(
        *arguments.recording_path, inputs.trajectory, inputs.parameters, writer,
        logger, inputs.camera);
    if (written.result.stats.scans_with_pose == 0) {
      throw std::runtime_error(
          mslam::noScanHasAPose(arguments, inputs.trajectory.stamp()));
    }
    if (written.result.color && written.result.color->points_colored == 0) {
      throw std::runtime_error(mslam::noPointHasAColor(*written.result.color));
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

void run(mslam::DenseCloudArguments arguments) {
  // Everything that can fail cheaply fails before the recording is read.
  const mslam::DenseCloudInputs inputs = mslam::loadDenseCloudInputs(arguments);
  auto logger = spdlog::stderr_color_mt("dense_cloud");
  logger->set_level(spdlog::level::warn);
  const auto written = writeCloud(arguments, inputs, logger);
  mslam::printDenseCloudSummary(arguments, inputs, written);
}

} // namespace

int main(int argc, char **argv) {
  const auto arguments = mslam::parseDenseCloudArguments(argc, argv);
  if (!arguments) {
    mslam::printDenseCloudUsage(argv[0]);
    return 1;
  }
  try {
    // Before anything is opened.
    mslam::refuseToOverwriteRunFile(arguments->output_path);
    run(*arguments);
    return 0;
  } catch (const std::exception &error) {
    std::fprintf(stderr, "error: %s\n", error.what());
    return 1;
  }
}
