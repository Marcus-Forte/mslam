// The part of SlamPipeline that answers requests: the switch between mapping
// and localization, set-pose, and the status that reports them.

#include "mslam/slam/SlamPipeline.hh"

#include "mslam/map/ConsolidateClouds.hh"
#include "mslam/slam/StageTimer.hh"
#include "mslam/slam/StatusReport.hh"

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <utility>

namespace mslam {

// --- Runtime mode switch ---------------------------------------------------

ModeChange SlamPipeline::refuseModeSwitch(SlamMode requested,
                                          std::string reason) {
  ModeChange out;
  out.mode = mode();
  out.result = ModeChange::Result::Refused;
  out.reason = std::move(reason);
  logger_->warn("Mode switch to {} refused: {}", toString(requested),
                out.reason);
  return out;
}

ModeChange SlamPipeline::setMode(SlamMode mode) {
  ModeChange out;
  out.mode = this->mode();
  if (mode == out.mode) {
    out.result = ModeChange::Result::NoOp;
    return out;
  }
  if (!config_.with_imu || !config_.with_lidar) {
    return refuseModeSwitch(mode, "the IMU and the LiDAR must both be on");
  }
  {
    const StageTimer timer(timings_.mode_switch);
    out = mode == SlamMode::Localization ? switchToLocalization()
                                         : switchToMapping();
  }
  if (out.switched()) {
    publishStatus();
  }
  return out;
}

std::optional<std::string> SlamPipeline::whyNotFreezable() const {
  if (seeding()) {
    return "the map is still seeding (the first scans)";
  }
  if (segment_.points == 0 &&
      std::none_of(
          background_.begin(), background_.end(),
          [](const auto &cloud) { return cloud && !cloud->empty(); })) {
    return "nothing has been published yet: the map to freeze is empty";
  }
  return std::nullopt;
}

std::unique_ptr<Localizer>
SlamPipeline::makeSwitchLocalizer(const Clouds &clouds) const {
  LocalizationMapParameters parameters;
  parameters.voxel_size = config_.map_parameters.resolution;
  parameters.max_points_per_voxel = config_.map_parameters.max_points_per_voxel;
  parameters.search_radius = config_.map_parameters.search_radius;
  parameters.coarse = coarseMapParameters(
      InitialAlignerParameters::fromLocalization(config_.localization),
      *logger_);
  return std::make_unique<Localizer>(
      LocalizationMap::forSwitch(clouds, parameters), makeAligner(),
      config_.localization, startHints(config_.localization),
      config_.imu_acceleration_scale, logger_);
}

ModeChange SlamPipeline::switchToLocalization() {
  if (auto reason = whyNotFreezable()) {
    return refuseModeSwitch(SlamMode::Localization, std::move(*reason));
  }

  // The pose graph first: seal the open keyframe, drain the worker and apply
  // the final result. The map is re-sent only if the drain moved it, so the
  // viewers match the map that is frozen.
  std::shared_ptr<const PoseGraphResult> result;
  if (graph_) {
    graph_->backend().finish();
    applyBackendResult();
    result = graph_->backend().latestResult();
  }

  Clouds clouds = background_;
  const Clouds &segment = graph_ ? result->map_clouds : segment_.increments;
  clouds.insert(clouds.end(), segment.begin(), segment.end());

  // The frozen map's build (ModeChange::build_ms): the fine and the coarse map.
  const auto build_start = std::chrono::steady_clock::now();
  std::unique_ptr<Localizer> localizer;
  try {
    localizer = makeSwitchLocalizer(clouds);
  } catch (const std::invalid_argument &error) {
    return refuseModeSwitch(SlamMode::Localization,
                            std::string("the frozen map cannot be built: ") +
                                error.what());
  }
  ModeChange out;
  out.build_ms = std::chrono::duration<double, std::milli>(
                     std::chrono::steady_clock::now() - build_start)
                     .count();
  const auto &statistics = localizer->map().statistics();
  out.map_points = statistics.points_kept;
  out.map_voxels = statistics.voxels;

  takeOverFrozenMap(std::move(localizer), result.get(), clouds);

  out.result = ModeChange::Result::Switched;
  out.mode = SlamMode::Localization;
  logger_->info("Switched to localization: frozen map {} points in {} voxels "
                "built in {:.1f} ms",
                out.map_points, out.map_voxels, out.build_ms);
  return out;
}

void SlamPipeline::takeOverFrozenMap(std::unique_ptr<Localizer> localizer,
                                     const PoseGraphResult *result,
                                     const Clouds &clouds) {
  localization_.episode_request_id = 0; // no hint: the pose is known
  localization_.tracking_fit = {};
  // The rows so far become fixed map-frame rows.
  fixRecords(result);
  if (graph_ && graph_->corrected()) {
    slam_.changeFrame(graph_->mapFromOdom()); // pose and velocity
  }
  map_ = localizer->map().registrationMap();
  slam_.setMap(map_);
  if (graph_) {
    appendGraph(finished_graph_, *result);
  }
  graph_.reset();
  // All of it is published: the background.
  background_ = consolidateClouds(clouds, LocalizationMap::kMaxChunkPoints);
  segment_ = {};

  localizer_ = std::move(localizer);
  localizer_->startTracking(slam_.getTransform());
  mode_segments_.push_back({SlamMode::Localization, std::nullopt});
  output_.updateMode(SlamMode::Localization);
  publishPose();
}

void SlamPipeline::fixRecords(const PoseGraphResult *result) {
  if (result == nullptr) {
    return; // odometry: the records already are map-frame rows
  }
  const std::vector<StampedPose> rows = resolveTrajectory(records_, result);
  for (std::size_t i = 0; i < records_.size(); ++i) {
    records_[i].T_odom_scan = rows[i].pose;
    records_[i].keyframe_id = -1;
  }
}

ModeChange SlamPipeline::switchToMapping() {
  const LocalizationState state = localizer_->state();
  if (state != LocalizationState::Tracking || localizer_->wantsScan()) {
    return refuseModeSwitch(
        SlamMode::Mapping,
        std::string("the Localizer is ") + std::string(toString(state)) +
            (state == LocalizationState::Tracking
                 ? " but its acceptance is not confirmed yet"
                 : ": there is no trustworthy pose to map from"));
  }

  // The frozen VoxelHashMap goes on as the mapping registration map, in the
  // current frame (the new odom frame).
  releaseLocalizer("setMode");
  segment_ = {};

  if (config_.strategy == SlamStrategy::PoseGraph) {
    // A fresh back end whose first keyframe opens at the current pose (its
    // gauge); no seed scans. The background (in the map frame) goes out as
    // fixed keyframes and the back end's keyframes follow.
    startBackend();
    graph_->publishBackgroundKeyframes();
    graph_->publishStatus();
  }

  mode_segments_.push_back({SlamMode::Mapping, std::nullopt});
  output_.updateMode(SlamMode::Mapping);
  publishPose();

  ModeChange out;
  out.result = ModeChange::Result::Switched;
  out.mode = SlamMode::Mapping;
  logger_->info("Switched to mapping: the frozen map ({} background clouds) "
                "is the registration map again",
                background_.size());
  return out;
}

// --- Control requests ------------------------------------------------------

RequestOutcome SlamPipeline::refuseSetPose(std::uint64_t request_id,
                                           std::string reason) {
  logger_->warn("SetPose {} refused: {}", request_id, reason);
  return endRequest({request_id, RequestKind::SetPose, RequestResult::Refused,
                     std::move(reason)});
}

RequestOutcome SlamPipeline::setPose(const AlignmentHint &hint, bool has_z,
                                     std::uint64_t request_id) {
  if (!localizer_) {
    return refuseSetPose(request_id,
                         "set_pose needs the localization mode; the pipeline "
                         "is mapping");
  }
  AlignmentHint resolved = hint;
  if (!has_z) {
    resolved.pose.z = localizer_->output().pose.translation().z();
  }
  try {
    localizer_->setPose(resolved);
  } catch (const std::invalid_argument &error) {
    return refuseSetPose(request_id, error.what());
  }
  localization_.episode_request_id = request_id;
  // The prior the Localizer shows changed with the hint.
  publishPose();
  return endRequest(
      {request_id, RequestKind::SetPose, RequestResult::Applied, {}});
}

RequestOutcome SlamPipeline::applyModeRequest(std::uint64_t request_id,
                                              SlamMode mode) {
  const ModeChange change = setMode(mode);
  RequestOutcome outcome;
  outcome.id = request_id;
  outcome.kind = RequestKind::SetMode;
  switch (change.result) {
  case ModeChange::Result::Switched:
    outcome.result = RequestResult::Applied;
    break;
  case ModeChange::Result::NoOp:
    outcome.result = RequestResult::NoOp;
    break;
  case ModeChange::Result::Refused:
    outcome.result = RequestResult::Refused;
    outcome.reason = change.reason;
    break;
  }
  return endRequest(std::move(outcome));
}

void SlamPipeline::noteSuperseded(std::uint64_t id, RequestKind kind) {
  endRequest({id, kind, RequestResult::Superseded,
              "replaced by a newer request before it was applied"});
}

RequestOutcome SlamPipeline::endRequest(RequestOutcome outcome) {
  logger_->info("Request {} ({}): {}{}{}", outcome.id, toString(outcome.kind),
                toString(outcome.result), outcome.reason.empty() ? "" : ": ",
                outcome.reason);
  recordRequest(outcome, status_);
  publishStatus();
  return outcome;
}

void SlamPipeline::publishStatus() {
  describeLocalization(localizer_.get(), localization_.tracking_fit,
                       localization_.episode_request_id, status_);
  // The trust of a pose ends with Tracking, whatever ended it: a scan, a
  // request or a switch.
  if (localizer_ && status_.state != LocalizationState::Tracking) {
    output_.updateTrust(std::nullopt);
  }
  output_.updateLocalizationStatus(status_);
}

} // namespace mslam
