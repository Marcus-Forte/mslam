#include "mslam/slam/SlamPipeline.hh"

#include <algorithm>

#include "mslam/slam/Transform.hh"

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
  if (localization) {
    startLocalization(*localization);
    return;
  }
  output_.updateMode(SlamMode::Mapping);
  if (config_.strategy == SlamStrategy::PoseGraph) {
    backend_ = std::make_unique<PoseGraphBackend>(config_.pose_graph, logger_);
    applied_result_ = backend_->latestResult();
    GraphStatus status;
    status.strategy = SlamStrategy::PoseGraph;
    output_.updateGraphStatus(status);
  }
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

  // Published once, in order; nothing in localization adds to it.
  output_.updateMode(SlamMode::Localization);
  std::size_t points = 0;
  for (const auto &chunk : localizer_->map().chunks()) {
    if (chunk && !chunk->empty()) {
      points += chunk->size();
      output_.updateMapIncrement(chunk);
    }
  }
  logger_->info("Localization start: map {} points ({} published), state {}",
                localizer_->map().statistics().points_kept, points,
                toString(localizer_->state()));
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

void SlamPipeline::pushImu(const msensor::IMUData &imu) { sync_.push(imu); }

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
  output_.updateTransformedScan(std::move(points));
  output_.updateMapIncrement(std::move(map_increment));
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
  for (; keyframes_sent_ < result->poses.size(); ++keyframes_sent_) {
    output_.addKeyframe(keyframes_sent_, result->poses[keyframes_sent_],
                        result->mini_maps[keyframes_sent_]);
  }
  if (result->map_version != keyframe_poses_map_version_) {
    keyframe_poses_map_version_ = result->map_version;
    output_.updateKeyframePoses(result->graph_version, result->poses);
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

void SlamPipeline::reset() {
  if (localizer_) {
    return resetLocalization();
  }
  sync_.clear();
  previous_scan_used_imu_ = false;
  slam_.ResetPose();
  map_->clear();
  if (backend_) {
    backend_->reset();
    applied_result_ = backend_->latestResult();
    T_map_odom_ = Eigen::Affine3d::Identity();
    corrected_ = false;
    published_map_version_ = applied_result_->map_version;
    resent_keyframes_ = 0;
    resent_sealed_ = 0;
    keyframes_sent_ = 0;
    keyframe_poses_map_version_ = applied_result_->map_version;
    GraphStatus status;
    status.strategy = SlamStrategy::PoseGraph;
    status.graph_version = applied_result_->graph_version;
    output_.updateGraphStatus(status);
  }
  records_.clear();
  output_.reset();
  publishPose();
  logger_->info("SLAM reset: pose, map and scan records cleared");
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
    // estimator was not predicted since its reset. Today the flag is false in
    // those states (reset() and an acceptance clear it); a setPose after a
    // Lost timeout (Step 5) would return to Initializing with it still true
    // from the last tracked scan, and the window would be sheared by a stale
    // velocity. There is no way to reach that state from the pipeline's API
    // before Step 5, so no test covers it yet: Step 5 must add one (a window
    // deskewed rotation-only after setPose from a tracked state).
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
  localizer_->onTracked(slam_.lastFit(), estimate, end_ns);
  last_scan_tracked_ = localizer_->lastScanTracked();
  if (last_scan_tracked_) {
    recordScan(scan, estimate, /*seed=*/false);
  }
  publishLocalizedScan();
}

void SlamPipeline::resetLocalization() {
  sync_.clear();
  previous_scan_used_imu_ = false;
  slam_.ResetPose();
  localizer_->reset();
  records_.clear();
  last_scan_tracked_ = false;
  accepted_scan_.reset();
  confirmed_scan_.reset();
  // The map stays and the output is not reset: its map epoch is unchanged, so
  // no viewer reloads the map.
  publishPose();
  logger_->info("SLAM reset (localization): estimator, synchronizer, records "
                "and Localizer cleared; the map is kept");
}

} // namespace mslam
