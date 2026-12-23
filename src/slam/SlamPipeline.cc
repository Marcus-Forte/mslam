#include "mslam/slam/SlamPipeline.hh"

#include <algorithm>

#include "mslam/slam/Transform.hh"

#include <iterator>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace mslam {

namespace {

using Clock = std::chrono::steady_clock;

std::chrono::nanoseconds since(Clock::time_point start) {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() -
                                                              start);
}

// Time the back end gets for a scan: the registration time, the scan's last
// point (docs/arch.md, "Time convention"); the first point's time when the
// scan has no per-point timing.
std::int64_t registrationTimeNs(const Scan &scan, unsigned points_per_second) {
  const auto end =
      ImuScanSynchronizer::scanEndTimestamp(scan, points_per_second);
  return static_cast<std::int64_t>(end.value_or(scan.header.timestamp));
}

// Scans registered with the IMU in either fusion mode.
std::size_t imuPathScans(const RegistrationStats &stats) {
  return stats.imu_scans + stats.dead_reckoning_scans;
}

// A pose as the output takes it: position and mslam's Euler angles.
Pose3D poseToOutput(const Eigen::Affine3d &T) {
  const Eigen::Matrix3d rotation = T.linear();
  const Eigen::Vector3d translation = T.translation();
  const Eigen::Vector3d euler = rotationToEuler(rotation);
  Pose3D out;
  out << translation.x(), translation.y(), translation.z(), euler.x(),
      euler.y(), euler.z();
  return out;
}

} // namespace

SlamPipeline::SlamPipeline(Slam &slam, const SlamConfiguration &config,
                           std::shared_ptr<spdlog::logger> logger,
                           ISlamOutput &output,
                           std::optional<LocalizationStart> localization)
    : slam_(slam), config_(config), logger_(std::move(logger)), output_(output),
      map_(slam.map()), preprocessor_(config.preprocessor, logger_),
      imu_to_lidar_(
          makeImuToLidar(config.imu_extrinsic, config.imu_acceleration_scale)),
      sync_(config.with_imu, config.preprocessor.points_per_second, logger_) {
  // Refused before anything is published, so no binary silently maps when it
  // was asked to localize (or the other way round).
  if (config_.mode == SlamMode::Localization && !localization) {
    throw std::invalid_argument(
        "slam.mode localization needs a LocalizationStart (the map)");
  }
  if (config_.mode != SlamMode::Localization && localization) {
    throw std::invalid_argument(
        "a LocalizationStart needs slam.mode localization");
  }
  if (imu_to_lidar_ && config_.with_imu) {
    std::ostringstream extrinsic;
    extrinsic << *config_.imu_extrinsic;
    logger_->info("IMU extrinsic (IMU in the LiDAR frame): {}; IMU samples are "
                  "converted to the LiDAR frame",
                  extrinsic.str());
  }
  confidence_monitor_.logIntroduction();
  if (localization) {
    startLocalization(*localization);
    return;
  }
  mode_segments_.push_back({SlamMode::Mapping, std::nullopt});
  output_.updateMode(SlamMode::Mapping);
  if (config_.strategy == SlamStrategy::PoseGraph) {
    startBackend();
    publishGraphStatus();
  }
  // Both starts publish the status at once: a viewer that asks before any
  // request would otherwise find none and hide the mode and pose controls.
  publishStatus();
  if (config_.preprocessor.deskew && !config_.with_imu) {
    // Said once here, not on every scan.
    logger_->warn("preprocessor.deskew is on but the IMU is off (imu: false): "
                  "no scan will be deskewed");
  }
  logger_->debug("Using downsample filter: {}",
                 toString(config_.preprocessor.downsample_filter));
}

void SlamPipeline::startLocalization(LocalizationStart &start) {
  // Everything that can be refused is checked before the first publication.
  if (!config_.with_imu || !config_.with_lidar) {
    throw std::invalid_argument(
        "a localization start needs the IMU and the LiDAR (stillness and the "
        "initial alignment use both)");
  }
  if (!start.map.holdsMap()) {
    throw std::invalid_argument("the LocalizationMap holds no map");
  }
  if (&start.map.map() != static_cast<const IMap *>(map_.get())) {
    throw std::invalid_argument(
        "the Slam must be constructed with the LocalizationMap's fine map "
        "(LocalizationMap::registrationMap()): it tracks in the frozen map");
  }
  std::vector<AlignmentHint> hints = start.hints.empty()
                                         ? startHints(config_.localization)
                                         : std::move(start.hints);
  std::unique_ptr<IInitialAligner> aligner = std::move(start.aligner);
  if (aligner == nullptr) {
    aligner = std::make_unique<InitialAligner>(
        InitialAlignerParameters::fromLocalization(config_.localization),
        logger_, config_.parameters.num_threads);
  }
  localization_map_path_ = std::move(start.map_path);
  localization_map_hash_ = std::move(start.map_hash);
  localizer_ = std::make_unique<Localizer>(
      std::move(start.map), std::move(aligner), config_.localization,
      std::move(hints), config_.imu_acceleration_scale, logger_);

  // No seed scans after a localization start (a later switch to mapping
  // continues in the map as it is).
  init_scan_count_ = kInitScans;
  mode_segments_.push_back({SlamMode::Localization, std::nullopt});

  // Published once, in order; nothing in localization adds to it. The chunks
  // are also the background of a later mapping segment.
  output_.updateMode(SlamMode::Localization);
  std::size_t points = 0;
  for (const auto &chunk : localizer_->map().chunks()) {
    if (chunk && !chunk->empty()) {
      points += chunk->size();
      output_.updateMapIncrement(chunk);
    }
  }
  background_ = consolidate(localizer_->map().chunks());
  logger_->info("Localization start: map {} points ({} published), state {}",
                localizer_->map().statistics().points_kept, points,
                toString(localizer_->state()));
  publishStatus();
}

Pose3D SlamPipeline::outputPose() const {
  if (!corrected_) {
    return slam_.getPose();
  }
  const Eigen::Affine3d pose = T_map_odom_ * slam_.getTransform();
  const Eigen::Matrix3d rotation = pose.linear();
  const Eigen::Vector3d translation = pose.translation();
  const Eigen::Vector3d euler = rotationToEuler(rotation);
  Pose3D out;
  out << translation.x(), translation.y(), translation.z(), euler.x(),
      euler.y(), euler.z();
  return out;
}

void SlamPipeline::publishPose() {
  if (localizer_) {
    // Tracking and Lost publish the estimator's pose (per IMU sample); the
    // other states the Localizer's: the prior, or the frozen last good pose.
    const LocalizerOutput out = localizer_->output();
    output_.updatePose(out.per_imu_sample ? outputPose()
                                          : poseToOutput(out.pose));
    return;
  }
  output_.updatePose(outputPose());
}

void SlamPipeline::pushImu(const msensor::IMUData &imu) {
  if (imu_to_lidar_) {
    sync_.push(imu_to_lidar_->convert(imu));
    return;
  }
  sync_.push(imu);
}

void SlamPipeline::processSyncedScan(const Scan &scan) {
  if (localizer_) {
    return processLocalizedScan(scan);
  }
  sync_.take(scan, window_);
  for (const auto &imu : window_.samples) {
    processImu(imu);
  }
  if (window_.split.has_value()) {
    processImu(*window_.split);
  }
  processScan(scan, window_.samples);
}

void SlamPipeline::processImu(const msensor::IMUData &imu) {
  if (localizer_) {
    throw std::logic_error(
        "SlamPipeline::processImu: in localization the Localizer decides when "
        "the estimator is predicted; use processSyncedScan()");
  }
  logger_->debug("Processing IMU @ {}, delta {} ms, seq nr {}, "
                 "raw_acc=[{}, {}, {}], raw_gyro=[{}, {}, {}]",
                 imu.header.timestamp,
                 (imu.header.timestamp - last_imu_time_ns_) * 1e-6,
                 imu.header.sequence_number, imu.ax, imu.ay, imu.az, imu.gx,
                 imu.gy, imu.gz);
  last_imu_time_ns_ = imu.header.timestamp;

  const auto start = Clock::now();
  slam_.Predict(imu);
  timings_.predict += since(start);
  publishPose();
}

void SlamPipeline::processScan(
    const Scan &scan, const std::vector<msensor::IMUData> &imu_samples) {
  if (localizer_) {
    throw std::logic_error(
        "SlamPipeline::processScan: localization takes scans through "
        "processSyncedScan() only");
  }
  ++timings_.scans;
  noteScan(scan);
  last_scan_tracked_ = init_scan_count_ >= kInitScans;

  if (init_scan_count_ < kInitScans) {
    initScan(scan);
    return;
  }
  if (!config_.with_lidar) {
    return;
  }

  if (backend_) {
    const auto backend_start = Clock::now();
    applyBackendResult();
    timings_.backend += since(backend_start);
  }

  logger_->debug("Processing Lidar scan with {} points @ {}, seq nr {}",
                 scan.points.size(), scan.header.timestamp,
                 scan.header.sequence_number);

  auto start = Clock::now();
  if (config_.preprocessor.deskew_translation) {
    deskew_motion_ = makeDeskewMotion();
    preprocessor_.process(scan, imu_samples, deskew_motion_, filtered_scan_);
  } else {
    preprocessor_.process(scan, imu_samples, filtered_scan_);
  }
  timings_.preprocess += since(start);
  logger_->debug("Preprocess: {} -> {} pts", scan.points.size(),
                 filtered_scan_.points.size());

  start = Clock::now();
  const auto imu_scans_before = imuPathScans(slam_.registrationStats());
  slam_.Update(filtered_scan_);
  previous_scan_used_imu_ =
      imuPathScans(slam_.registrationStats()) > imu_scans_before;
  timings_.update += since(start);
  publishConfidence(
      timings_.scans,
      registrationTimeNs(scan, config_.preprocessor.points_per_second));

  publishPose();

  start = Clock::now();
  std::chrono::nanoseconds backend_elapsed{};
  PointCloud owned;
  const Eigen::Affine3d T_odom_scan = slam_.getTransform();
  transformCloud(T_odom_scan, filtered_scan_.points);
  if (backend_) {
    // The points are in the odom frame now and insertAndPublish() consumes
    // them. The back end builds its mini maps from them.
    const auto backend_start = Clock::now();
    owned = backend_->onScan(
        registrationTimeNs(scan, config_.preprocessor.points_per_second),
        T_odom_scan, filtered_scan_.points);
    backend_elapsed = since(backend_start);
    timings_.backend += backend_elapsed;
  }
  recordScan(scan, T_odom_scan, /*seed=*/false);
  insertAndPublish(filtered_scan_.points, backend_ ? &owned : nullptr);
  timings_.map_insert += since(start) - backend_elapsed;

  // After a reset there are no seed scans to seal the origin keyframe, and the
  // viewers draw only sealed ones: seal it after as many scans, unless the
  // motion already did. After recordScan(): this scan is still in keyframe 0.
  if (origin_seal_countdown_ > 0 && --origin_seal_countdown_ == 0 &&
      backend_->sealedKeyframes() == 0) {
    const auto seal_start = Clock::now();
    backend_->sealOpenKeyframe(CloseReason::Seed);
    timings_.backend += since(seal_start);
  }
}

DeskewMotion SlamPipeline::makeDeskewMotion() const {
  const SlamState &state = slam_.state();
  DeskewMotion motion;
  // The state's orientation is used for this one rotation only: the deskew
  // integrates its own SO(3) from the gyro, so the Euler angles' singularity
  // does not leak into the points.
  const Eigen::Matrix3d R = eulerToRotation(state.rotation);
  const Eigen::Vector3d velocity_body = R.transpose() * state.velocity;
  if (state.gyro_bias.allFinite() && velocity_body.allFinite()) {
    motion.gyro_bias = state.gyro_bias;
    motion.velocity_end_body = velocity_body;
    // A velocity is only an estimate after a scan registered with the IMU;
    // before that (seed scans, reset) or after a LiDAR-only scan it is zero by
    // construction, not measured.
    motion.translate = previous_scan_used_imu_;
  }
  return motion;
}

void SlamPipeline::initScan(const Scan &scan) {
  const auto start = Clock::now();
  auto filtered_scan = preprocessor_.filterNearCenter(scan);
  timings_.preprocess += since(start);

  PointCloud owned;
  if (backend_) {
    // Init scans sit in the sensor frame at the identity pose: they form the
    // first keyframe.
    const auto backend_start = Clock::now();
    owned = backend_->onScan(
        registrationTimeNs(scan, config_.preprocessor.points_per_second),
        Eigen::Affine3d::Identity(), filtered_scan->points,
        /*seed_scan=*/true);
    timings_.backend += since(backend_start);
  }
  // Before sealOpenKeyframe(): the last seed scan is still in keyframe 0.
  recordScan(scan, Eigen::Affine3d::Identity(), /*seed=*/true);
  const auto insert_start = Clock::now();
  insertAndPublish(filtered_scan->points, backend_ ? &owned : nullptr);
  timings_.map_insert += since(insert_start);
  ++init_scan_count_;
  previous_scan_used_imu_ = false;

  if (backend_ && init_scan_count_ == kInitScans) {
    // The seed scans, at the identity pose, are the origin keyframe: the
    // gauge, in the graph (and on screen) before the first registered scan.
    // The next scan opens keyframe 1. The result reaches applyBackendResult()
    // at the start of the next scan (at once when synchronous, a little later
    // with the worker); keyframes_sent_ makes sure it is published once.
    const auto backend_start = Clock::now();
    backend_->sealOpenKeyframe(CloseReason::Seed);
    timings_.backend += since(backend_start);
  }

  if (logger_->should_log(spdlog::level::info)) {
    logger_->info("Init scan {}/{}. Map points: {}", init_scan_count_,
                  kInitScans, map_->getPointCloudRepresentation().size());
  }
  slam_.ResetImuPreintegration();
}

void SlamPipeline::publishConfidence(std::size_t scan, std::int64_t stamp_ns) {
  const RegistrationConfidence &confidence = slam_.lastConfidence();
  if (confidence_monitor_.add(scan, stamp_ns, confidence)) {
    confidence_status_.window = confidence_monitor_.lastWindow();
  }
  ScanConfidenceStatus &out = confidence_status_.scan.emplace();
  out.scan = scan;
  out.stamp_ns = stamp_ns;
  out.confidence = confidence;
  // The pose covariance in the frame of the published pose (outputPose()).
  out.published_pose_covariance =
      corrected_
          ? transformPoseCovariance(T_map_odom_, confidence.pose_covariance)
          : confidence.pose_covariance;
  output_.updateConfidence(confidence_status_);
}

void SlamPipeline::clearConfidence() {
  confidence_status_ = {};
  output_.updateConfidence(confidence_status_);
}

void SlamPipeline::recordScan(const Scan &scan,
                              const Eigen::Affine3d &T_odom_scan, bool seed) {
  ScanRecord record;
  record.stamp_ns =
      registrationTimeNs(scan, config_.preprocessor.points_per_second);
  record.T_odom_scan = T_odom_scan;
  record.keyframe_id =
      backend_ ? static_cast<std::int64_t>(backend_->sealedKeyframes()) : -1;
  record.seed = seed;
  records_.push_back(record);
}

void SlamPipeline::insertAndPublish(PointCloud &points, PointCloud *owned) {
  auto map_increment = map_->addScan(points);
  pruneMap();

  if (owned != nullptr) {
    // Pose-graph strategy: publish only what this scan added to the open
    // keyframe's owned voxels (odom frame), not the registration map's
    // increment, so the map the viewers accumulate has each voxel owned once
    // and at most max_points_per_voxel points in it.
    map_increment = std::move(*owned);
  }

  if (corrected_) {
    // The registration map stays in the odom frame; what is published is in
    // the map frame.
    transformCloud(T_map_odom_, points);
    transformCloud(T_map_odom_, map_increment);
  }
  segment_points_ += map_increment.size();
  output_.updateTransformedScan(std::move(points));
  if (owned != nullptr) {
    output_.updateMapIncrement(std::move(map_increment));
    return;
  }
  // Odometry: published as a shared cloud (the server keeps the very object)
  // and kept, so a switch to localization freezes what was published without
  // a copy of the map.
  auto shared = std::make_shared<const PointCloud>(std::move(map_increment));
  if (!shared->empty()) {
    segment_increments_.push_back(shared);
  }
  output_.updateMapIncrement(std::move(shared));
}

void SlamPipeline::pruneMap() {
  const auto pose = slam_.getPose();
  map_->prune(Point{static_cast<float>(pose[0]), static_cast<float>(pose[1]),
                    static_cast<float>(pose[2])},
              config_.map_parameters.max_range,
              config_.map_parameters.max_voxels);
}

void SlamPipeline::applyBackendResult(bool force_resend) {
  auto result = backend_->latestResult();
  if (result == applied_result_ && !force_resend) {
    return;
  }
  applied_result_ = result;
  T_map_odom_ = result->T_map_odom;
  corrected_ = !T_map_odom_.matrix().isIdentity(0.0);

  if (force_resend || result->map_version != published_map_version_) {
    resendMap(*result);
  } else if (resent_keyframes_ < resent_sealed_ &&
             result->map_clouds.size() > resent_keyframes_) {
    // The worker was behind at the last re-send: those keyframes' scans were
    // wiped with the old map, so give their clouds now.
    const std::size_t end = std::min(result->map_clouds.size(), resent_sealed_);
    for (; resent_keyframes_ < end; ++resent_keyframes_) {
      output_.updateMapIncrement(result->map_clouds[resent_keyframes_]);
    }
  }

  // Keyframe-aware outputs: each new keyframe once (its mini map in its own
  // frame), then only poses when an optimization moved them.
  // After a switch to mapping the output's ids start with the background
  // keyframes (keyframe_offset_ of them, at the identity); the back end's own
  // ids, the records and GraphStatus::keyframes stay un-offset.
  for (; keyframes_sent_ < result->poses.size(); ++keyframes_sent_) {
    output_.addKeyframe(keyframe_offset_ + keyframes_sent_,
                        result->poses[keyframes_sent_],
                        result->mini_maps[keyframes_sent_]);
  }
  if (result->map_version != keyframe_poses_map_version_) {
    keyframe_poses_map_version_ = result->map_version;
    if (keyframe_offset_ == 0) {
      output_.updateKeyframePoses(result->graph_version, result->poses);
    } else {
      std::vector<Eigen::Affine3d> table(keyframe_offset_,
                                         Eigen::Affine3d::Identity());
      table.insert(table.end(), result->poses.begin(), result->poses.end());
      output_.updateKeyframePoses(result->graph_version, table);
    }
  }

  GraphStatus status;
  status.strategy = SlamStrategy::PoseGraph;
  status.graph_version = result->graph_version;
  status.keyframes = result->stats.keyframes;
  status.loop_closures = result->stats.loop_edges;
  output_.updateGraphStatus(status);
}

void SlamPipeline::resendMap(const PoseGraphResult &result) {
  ++timings_.map_resends;
  published_map_version_ = result.map_version;
  output_.clearMap(); // keyframes stay valid: only the point map is re-sent
  // The background first: the clear wiped it from the viewers' map too, and it
  // is not part of the graph.
  for (const auto &cloud : background_) {
    output_.updateMapIncrement(cloud);
  }
  for (const auto &cloud : result.map_clouds) {
    if (cloud && !cloud->empty()) {
      output_.updateMapIncrement(cloud);
    }
  }
  resent_keyframes_ = result.map_clouds.size();
  resent_sealed_ = backend_->sealedKeyframes();
  if (backend_->hasOpenKeyframe()) {
    PointCloud open = backend_->openMiniMap();
    transformCloud(
        Eigen::Affine3d(T_map_odom_ * backend_->openKeyframePoseOdom()), open);
    if (!open.empty()) {
      output_.updateMapIncrement(std::move(open));
    }
  }
}

void SlamPipeline::finish() {
  if (!backend_) {
    return;
  }
  const auto start = Clock::now();
  backend_->finish();
  // Everything is a keyframe now: re-send the map as the final keyframe clouds.
  applyBackendResult(true);
  timings_.backend += since(start);
}

void SlamPipeline::startBackend() {
  backend_ = std::make_unique<PoseGraphBackend>(config_.pose_graph, logger_);
  syncBackendBookkeeping();
}

void SlamPipeline::syncBackendBookkeeping() {
  applied_result_ = backend_->latestResult();
  T_map_odom_ = Eigen::Affine3d::Identity();
  corrected_ = false;
  published_map_version_ = applied_result_->map_version;
  resent_keyframes_ = 0;
  resent_sealed_ = 0;
  keyframes_sent_ = 0;
  keyframe_poses_map_version_ = applied_result_->map_version;
  origin_seal_countdown_ = 0;
}

void SlamPipeline::publishGraphStatus() {
  GraphStatus status;
  status.strategy = SlamStrategy::PoseGraph;
  status.graph_version = applied_result_->graph_version;
  output_.updateGraphStatus(status);
}

void SlamPipeline::reset() {
  const bool was_localizing = localizer_ != nullptr;
  if (was_localizing) {
    // The frozen VoxelHashMap is the one the estimator registers against: it is
    // unfrozen and cleared below, and the empty map is the mapping run's map.
    const std::shared_ptr<VoxelHashMap> released = localizer_->releaseMap();
    if (static_cast<const IMap *>(released.get()) != map_.get()) {
      throw std::logic_error(
          "SlamPipeline::reset: the registration map is not the frozen map");
    }
    localizer_.reset();
    last_scan_tracked_ = false;
    accepted_scan_.reset();
    confirmed_scan_.reset();
    episode_request_id_ = 0;
    tracking_fit_ = {};
    // The map is gone: the TUM header must not name it.
    localization_map_path_.clear();
    localization_map_hash_.clear();
  }
  sync_.clear();
  if (imu_to_lidar_) {
    imu_to_lidar_->reset();
  }
  previous_scan_used_imu_ = false;
  slam_.ResetPose();
  map_->clear();
  if (backend_) {
    backend_->reset();
    syncBackendBookkeeping();
    publishGraphStatus();
  } else if (config_.strategy == SlamStrategy::PoseGraph) {
    // Came from a localization start: no back end was ever made.
    startBackend();
    publishGraphStatus();
  }
  // After the bookkeeping above, which clears it.
  origin_seal_countdown_ = backend_ ? kInitScans : 0;
  records_.clear();
  // The map is gone, the background with it, and the run starts over in
  // mapping (from localization too; no seed scans, see init_scan_count_).
  background_.clear();
  segment_increments_.clear();
  segment_points_ = 0;
  keyframe_offset_ = 0;
  mode_segments_.assign(1, ModeSegment{SlamMode::Mapping, std::nullopt});
  clearConfidence();
  output_.reset();
  if (was_localizing) {
    output_.updateMode(SlamMode::Mapping);
    publishStatus();
  }
  publishPose();
  logger_->info("SLAM reset{}: pose, map and scan records cleared",
                was_localizing ? " (back to mapping, the map is dropped)" : "");
}

// --- Localization ---------------------------------------------------------
//
// The methods below run only with a Localizer; the mapping code above never
// reaches them and they never write the map (it is frozen: a stray write
// throws).

void SlamPipeline::predictLocalized(const msensor::IMUData &imu) {
  logger_->debug("Processing IMU @ {}, delta {} ms, seq nr {}",
                 imu.header.timestamp,
                 (imu.header.timestamp - last_imu_time_ns_) * 1e-6,
                 imu.header.sequence_number);
  last_imu_time_ns_ = imu.header.timestamp;
  const auto start = Clock::now();
  slam_.Predict(imu);
  timings_.predict += since(start);
  publishPose();
}

void SlamPipeline::preprocessLocalized(const Scan &scan) {
  const auto start = Clock::now();
  if (config_.preprocessor.deskew_translation) {
    deskew_motion_ = makeDeskewMotion();
    // Initializing (and the scans ignored while waiting) deskew rotation-only,
    // whatever previous_scan_used_imu_ says: no velocity is known there, the
    // estimator was not predicted since its reset. The flag is false after
    // reset() and an acceptance, but not after setPose(): the last tracked
    // scan left it true, and without this guard the new window would be
    // sheared by a stale velocity (SlamPipelineLocalization.
    // ASetPoseFromTrackingDeskewsTheNextWindowRotationOnly).
    if (localizer_->state() == LocalizationState::Initializing ||
        localizer_->state() == LocalizationState::WaitingForPose) {
      deskew_motion_.translate = false;
    }
    preprocessor_.process(scan, window_.samples, deskew_motion_,
                          filtered_scan_);
  } else {
    preprocessor_.process(scan, window_.samples, filtered_scan_);
  }
  timings_.preprocess += since(start);
}

void SlamPipeline::publishLocalizedScan() {
  // One pose (once per scan unless Tracking or Lost, which published per IMU
  // sample) and exactly one transformed scan, at the Localizer's pose: the
  // prior while Initializing, the estimate while tracking, the frozen last good
  // pose while waiting.
  publishPose();
  transformCloud(localizer_->output().pose, filtered_scan_.points);
  output_.updateTransformedScan(std::move(filtered_scan_.points));
}

void SlamPipeline::processLocalizedScan(const Scan &scan) {
  ++timings_.scans;
  noteScan(scan);
  last_scan_tracked_ = false;
  // Always, or the synchronizer's queue overflows during a long initialization.
  sync_.take(scan, window_);
  const auto end_ns = static_cast<std::uint64_t>(
      registrationTimeNs(scan, config_.preprocessor.points_per_second));

  bool preprocessed = false;
  if (localizer_->wantsScan()) {
    // Initializing (the window takes the preprocessed scan; rotation-only
    // deskew, since no scan was registered since the last reset), the first
    // scan after an acceptance (its samples decide whether the sensor stayed
    // still; the cloud is unused) or WaitingForPose (ignored). The estimator is
    // not touched: no Predict.
    static const PointCloud kNoPoints;
    const bool initializing =
        localizer_->state() == LocalizationState::Initializing;
    if (initializing) {
      preprocessLocalized(scan);
      preprocessed = true;
    }
    const LocalizerDecision decision = localizer_->onScan(
        window_.samples, initializing ? filtered_scan_.points : kNoPoints,
        end_ns);
    if (decision.outcome == LocalizerOutcome::Accepted) {
      slam_.resetTo(decision.pose, decision.reset_stamp_ns);
      previous_scan_used_imu_ = false;
      accepted_scan_ = timings_.scans;
    }
    if (decision.outcome != LocalizerOutcome::Confirmed) {
      if (!preprocessed) {
        preprocessLocalized(scan);
      }
      publishLocalizedScan();
      publishStatus();
      return;
    }
    // The sensor was still across the alignment: the window's scans have a pose
    // each, written now, and this scan is registered like any other.
    confirmed_scan_ = timings_.scans;
    for (const std::uint64_t stamp : decision.window_stamps) {
      ScanRecord record;
      record.stamp_ns = static_cast<std::int64_t>(stamp);
      record.T_odom_scan = decision.pose;
      records_.push_back(record);
    }
  }

  // Tracking and Lost: the normal path of a scan, without insertion, pruning,
  // back end or map increment.
  for (const auto &imu : window_.samples) {
    predictLocalized(imu);
  }
  if (window_.split.has_value()) {
    predictLocalized(*window_.split);
  }
  preprocessLocalized(scan);

  auto start = Clock::now();
  const auto imu_scans_before = imuPathScans(slam_.registrationStats());
  slam_.Update(filtered_scan_);
  previous_scan_used_imu_ =
      imuPathScans(slam_.registrationStats()) > imu_scans_before;
  timings_.update += since(start);

  const Eigen::Affine3d estimate = slam_.getTransform();
  tracking_fit_ = slam_.lastFit();
  localizer_->onTracked(slam_.lastFit(), estimate, end_ns);
  last_scan_tracked_ = localizer_->lastScanTracked();
  if (last_scan_tracked_ &&
      localizer_->state() == LocalizationState::Tracking) {
    publishConfidence(timings_.scans, static_cast<std::int64_t>(end_ns));
  }
  if (last_scan_tracked_) {
    recordScan(scan, estimate, /*seed=*/false);
  }
  publishLocalizedScan();
  publishStatus();
}

// --- Runtime mode switch ---------------------------------------------------

void SlamPipeline::noteScan(const Scan &scan) {
  if (!mode_segments_.empty() && !mode_segments_.back().start_ns) {
    mode_segments_.back().start_ns =
        registrationTimeNs(scan, config_.preprocessor.points_per_second);
  }
}

std::vector<std::shared_ptr<const PointCloud>> SlamPipeline::consolidate(
    const std::vector<std::shared_ptr<const PointCloud>> &clouds) {
  constexpr std::size_t kMax = LocalizationMap::kMaxChunkPoints;
  std::vector<std::shared_ptr<const PointCloud>> out;
  std::vector<std::shared_ptr<const PointCloud>> run;
  std::size_t run_points = 0;
  const auto flush = [&] {
    if (run.size() == 1) {
      out.push_back(std::move(run.front()));
    } else if (run.size() > 1) {
      auto merged = std::make_shared<PointCloud>();
      merged->reserve(run_points);
      for (const auto &cloud : run) {
        merged->insert(merged->end(), cloud->begin(), cloud->end());
      }
      out.push_back(std::move(merged));
    }
    run.clear();
    run_points = 0;
  };
  for (const auto &cloud : clouds) {
    if (!cloud || cloud->empty()) {
      continue;
    }
    if (run_points + cloud->size() > kMax) {
      flush();
    }
    run.push_back(cloud);
    run_points += cloud->size();
  }
  flush();
  return out;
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

ModeChange SlamPipeline::setMode(SlamMode mode) {
  ModeChange out;
  out.mode = this->mode();
  if (mode == out.mode) {
    out.result = ModeChange::Result::NoOp;
    return out;
  }
  const auto refuse = [&](std::string reason) {
    out.result = ModeChange::Result::Refused;
    out.reason = std::move(reason);
    logger_->warn("Mode switch to {} refused: {}", toString(mode), out.reason);
    return out;
  };
  if (!config_.with_imu || !config_.with_lidar) {
    return refuse("the IMU and the LiDAR must both be on");
  }
  const auto start = Clock::now();
  out = mode == SlamMode::Localization ? switchToLocalization()
                                       : switchToMapping();
  timings_.mode_switch += since(start);
  if (out.switched()) {
    publishStatus();
  }
  return out;
}

// --- Control requests ------------------------------------------------------

RequestOutcome SlamPipeline::setPose(const AlignmentHint &hint, bool has_z,
                                     std::uint64_t request_id) {
  RequestOutcome outcome;
  outcome.id = request_id;
  outcome.kind = RequestKind::SetPose;
  if (!localizer_) {
    outcome.result = RequestResult::Refused;
    outcome.reason = "set_pose needs the localization mode; the pipeline is "
                     "mapping";
    logger_->warn("SetPose {} refused: {}", request_id, outcome.reason);
    return endRequest(std::move(outcome));
  }
  AlignmentHint resolved = hint;
  if (!has_z) {
    resolved.pose.z = localizer_->output().pose.translation().z();
  }
  try {
    localizer_->setPose(resolved);
  } catch (const std::invalid_argument &error) {
    outcome.result = RequestResult::Refused;
    outcome.reason = error.what();
    logger_->warn("SetPose {} refused: {}", request_id, outcome.reason);
    return endRequest(std::move(outcome));
  }
  episode_request_id_ = request_id;
  // The prior the Localizer shows changed with the hint.
  publishPose();
  outcome.result = RequestResult::Applied;
  return endRequest(std::move(outcome));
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
  RequestOutcome outcome;
  outcome.id = id;
  outcome.kind = kind;
  outcome.result = RequestResult::Superseded;
  outcome.reason = "replaced by a newer request before it was applied";
  endRequest(std::move(outcome));
}

RequestOutcome SlamPipeline::endRequest(RequestOutcome outcome) {
  logger_->info("Request {} ({}): {}{}{}", outcome.id, toString(outcome.kind),
                toString(outcome.result), outcome.reason.empty() ? "" : ": ",
                outcome.reason);
  status_.last_request = outcome;
  auto &recent = status_.recent_requests;
  if (recent.size() >= LocalizationStatus::kRecentRequests) {
    recent.erase(recent.begin());
  }
  recent.push_back(outcome);
  publishStatus();
  return outcome;
}

void SlamPipeline::publishStatus() {
  LocalizationStatus &status = status_;
  status.mode = mode();
  status.episode_request_id = episode_request_id_;
  status.has_alignment = false;
  status.has_tracking_fit = false;
  status.map_points = 0;
  status.map_voxels = 0;
  status.attempts = 0;
  status.lost_scans = 0;
  status.lost_runs = 0;
  status.longest_lost_run = 0;
  status.state = LocalizationState::Initializing;
  if (localizer_) {
    status.state = localizer_->state();
    if (const auto &alignment = localizer_->lastAlignment()) {
      status.has_alignment = true;
      status.alignment_reason = alignment->reason;
      status.alignment_matched_fraction = alignment->fit.matchedFraction();
      status.alignment_rms_m = alignment->fit.rms_m;
      status.alignment_uniqueness = alignment->uniqueness;
      status.translation_information = alignment->translation_information;
      status.rotation_information = alignment->rotation_information;
    }
    if (tracking_fit_.valid) {
      status.has_tracking_fit = true;
      status.tracking_matched_fraction = tracking_fit_.matchedFraction();
      status.tracking_rms_m = tracking_fit_.rms_m;
    }
    const auto &map = localizer_->map().statistics();
    status.map_points = map.points_kept;
    status.map_voxels = map.voxels;
    status.attempts = localizer_->attempts();
    const LocalizerCounters &counters = localizer_->counters();
    status.lost_scans = counters.lost_scans;
    status.lost_runs = counters.lost_runs;
    status.longest_lost_run = counters.longest_lost_run;
  }
  output_.updateLocalizationStatus(status);
}

ModeChange SlamPipeline::switchToLocalization() {
  ModeChange out;
  out.mode = SlamMode::Mapping;
  const auto refuse = [&](std::string reason) {
    out.result = ModeChange::Result::Refused;
    out.reason = std::move(reason);
    logger_->warn("Mode switch to localization refused: {}", out.reason);
    return out;
  };
  if (seeding()) {
    return refuse("the map is still seeding (the first scans)");
  }
  if (segment_points_ == 0 &&
      std::none_of(
          background_.begin(), background_.end(),
          [](const auto &cloud) { return cloud && !cloud->empty(); })) {
    return refuse("nothing has been published yet: the map to freeze is empty");
  }

  // The pose graph first: seal the open keyframe, drain the worker and apply
  // the final result. The map is re-sent only if the drain moved it, so the
  // viewers match the map that is frozen.
  std::shared_ptr<const PoseGraphResult> result;
  if (backend_) {
    backend_->finish();
    applyBackendResult(false);
    result = backend_->latestResult();
  }

  std::vector<std::shared_ptr<const PointCloud>> clouds = background_;
  const auto &segment = backend_ ? result->map_clouds : segment_increments_;
  clouds.insert(clouds.end(), segment.begin(), segment.end());

  // The frozen map's build (ModeChange::build_ms): the fine and the coarse map.
  const auto build_start = Clock::now();
  LocalizationMapParameters parameters;
  parameters.voxel_size = config_.map_parameters.resolution;
  parameters.max_points_per_voxel = config_.map_parameters.max_points_per_voxel;
  parameters.search_radius = config_.map_parameters.search_radius;
  parameters.coarse = coarseMapParameters(
      InitialAlignerParameters::fromLocalization(config_.localization),
      *logger_);
  std::unique_ptr<Localizer> localizer;
  try {
    localizer = std::make_unique<Localizer>(
        LocalizationMap::forSwitch(clouds, parameters),
        std::make_unique<InitialAligner>(
            InitialAlignerParameters::fromLocalization(config_.localization),
            logger_, config_.parameters.num_threads),
        config_.localization, startHints(config_.localization),
        config_.imu_acceleration_scale, logger_);
  } catch (const std::invalid_argument &error) {
    return refuse(std::string("the frozen map cannot be built: ") +
                  error.what());
  }
  out.build_ms =
      std::chrono::duration<double, std::milli>(Clock::now() - build_start)
          .count();
  const auto &statistics = localizer->map().statistics();
  out.map_points = statistics.points_kept;
  out.map_voxels = statistics.voxels;

  // From here nothing can fail. The rows so far become fixed map-frame rows.
  episode_request_id_ = 0; // no hint: the pose is known
  tracking_fit_ = {};
  fixRecords(result.get());
  if (corrected_) {
    slam_.changeFrame(T_map_odom_); // pose and velocity into the map frame
  }
  const std::shared_ptr<IMap> frozen = localizer->map().registrationMap();
  slam_.setMap(frozen);
  map_ = frozen;
  T_map_odom_ = Eigen::Affine3d::Identity();
  corrected_ = false;
  backend_.reset();
  applied_result_.reset();
  published_map_version_ = 0;
  resent_keyframes_ = 0;
  resent_sealed_ = 0;
  keyframes_sent_ = 0;
  keyframe_poses_map_version_ = 0;
  origin_seal_countdown_ = 0;
  keyframe_offset_ = 0;
  background_ = consolidate(clouds); // all of it is published: the background
  segment_increments_.clear();
  segment_points_ = 0;

  localizer_ = std::move(localizer);
  localizer_->startTracking(slam_.getTransform());
  mode_segments_.push_back({SlamMode::Localization, std::nullopt});
  output_.updateMode(SlamMode::Localization);
  publishPose();

  out.result = ModeChange::Result::Switched;
  out.mode = SlamMode::Localization;
  logger_->info("Switched to localization: frozen map {} points in {} voxels "
                "built in {:.1f} ms",
                out.map_points, out.map_voxels, out.build_ms);
  return out;
}

ModeChange SlamPipeline::switchToMapping() {
  ModeChange out;
  out.mode = SlamMode::Localization;
  if (localizer_->state() != LocalizationState::Tracking ||
      localizer_->wantsScan()) {
    out.result = ModeChange::Result::Refused;
    out.reason = std::string("the Localizer is ") +
                 std::string(toString(localizer_->state())) +
                 (localizer_->state() == LocalizationState::Tracking
                      ? " but its acceptance is not confirmed yet"
                      : ": there is no trustworthy pose to map from");
    logger_->warn("Mode switch to mapping refused: {}", out.reason);
    return out;
  }

  // The frozen VoxelHashMap is the one the estimator registers against: it is
  // unfrozen and goes on as the mapping registration map, in the current frame
  // (the new odom frame).
  const std::shared_ptr<VoxelHashMap> released = localizer_->releaseMap();
  if (static_cast<const IMap *>(released.get()) != map_.get()) {
    throw std::logic_error(
        "SlamPipeline::setMode: the registration map is not the frozen map");
  }
  localizer_.reset();
  last_scan_tracked_ = false;
  T_map_odom_ = Eigen::Affine3d::Identity();
  corrected_ = false;
  segment_increments_.clear();
  segment_points_ = 0;

  if (config_.strategy == SlamStrategy::PoseGraph) {
    // A fresh back end whose first keyframe opens at the current pose (its
    // gauge); no seed scans. The keyframe stream starts a new epoch, and the
    // background goes out as fixed keyframes at the identity (its clouds are
    // in the map frame): the viewers show it and the back end's keyframes
    // follow with their ids offset.
    startBackend();
    output_.resetKeyframes();
    keyframe_offset_ = background_.size();
    for (std::size_t i = 0; i < background_.size(); ++i) {
      output_.addKeyframe(i, Eigen::Affine3d::Identity(), background_[i]);
    }
    if (keyframe_offset_ > 0) {
      const std::vector<Eigen::Affine3d> table(keyframe_offset_,
                                               Eigen::Affine3d::Identity());
      output_.updateKeyframePoses(applied_result_->graph_version, table);
    }
    publishGraphStatus();
  }

  mode_segments_.push_back({SlamMode::Mapping, std::nullopt});
  output_.updateMode(SlamMode::Mapping);
  publishPose();

  out.result = ModeChange::Result::Switched;
  out.mode = SlamMode::Mapping;
  logger_->info("Switched to mapping: the frozen map ({} background clouds) "
                "is the registration map again",
                background_.size());
  return out;
}

} // namespace mslam
