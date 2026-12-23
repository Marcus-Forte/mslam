#include "mslam/slam/ScanSequenceRegistration.hh"

#include "mslam/slam/CorrespondenceFinderLogger.hh"
#include "mslam/slam/Transform.hh"

#include <algorithm>
#include <cmath>

namespace mslam {

ScanSequenceRegistration::ScanSequenceRegistration(
    const ScanSequenceParameters &parameters,
    std::shared_ptr<spdlog::logger> logger)
    : parameters_(parameters), logger_(logger),
      map_(parameters.map_resolution, parameters.max_points_per_voxel),
      executor_(makeParallelExecutor(parameters.num_threads, *logger)),
      context_(std::make_shared<moptim::ExecutionContext>()),
      registration_(parameters.icp.registration_iterations,
                    parameters.icp.optimizer_iterations,
                    parameters.icp.max_correspondence_distance, logger,
                    createLoggingCorrespondenceFinder(logger, executor_),
                    executor_, context_),
      fit_(parameters.icp, logger,
           createLoggingCorrespondenceFinder(logger, executor_), executor_,
           context_) {
  context_->setThreads(parameters.num_threads);
  const SearchRadius radius = searchRadiusForGate(
      parameters.icp.max_correspondence_distance, parameters.map_resolution);
  search_radius_ = radius.voxels;
  map_.setNumAdjacentVoxelSearch(search_radius_);
  logger_->info("map search radius: {} voxels of {} m", search_radius_,
                parameters.map_resolution);
  if (radius.clamped) {
    logger_->warn("max_correspondence_distance {} m needs {} voxels of {} m; "
                  "clamped to {}, so the effective gate is about {} m",
                  parameters.icp.max_correspondence_distance, radius.wanted,
                  parameters.map_resolution, search_radius_,
                  search_radius_ * parameters.map_resolution);
  }
}

SequenceStep
ScanSequenceRegistration::add(const PointCloud &cloud,
                              const std::optional<Pose3D> &measured_pose) {
  SequenceStep step;
  step.input_points = cloud.size();
  filter_.apply(cloud, -1.0F, parameters_.voxel_size,
                DownsampleFilter::VoxelGrid, 0.0F, thinned_);
  step.used_points = thinned_.size();

  step.registered = clouds_added_ > 0;
  step.prior_measured = measured_pose.has_value();
  step.prior = measured_pose ? toSlamState(*measured_pose)
                             : (step.registered ? pose_ : SlamState{});

  if (step.registered) {
    step.pose = registration_.Align(step.prior, map_, thinned_);
    step.first_round = registration_.lastFirstRound();

    // Fit of the result, measured against the map as it was for the alignment.
    const RegistrationFit fit =
        measureFit(fit_, map_, thinned_, toAffine(step.pose));
    step.matched_points = fit.matched;
    step.rms_m = fit.rms_m;
  } else {
    step.pose = step.prior;
  }

  placed_ = thinned_;
  const Eigen::Affine3d placement = toAffine(step.pose);
  transformCloud(placement, placed_);
  map_.addScan(placed_);

  pose_ = step.pose;
  ++clouds_added_;
  return step;
}

} // namespace mslam
