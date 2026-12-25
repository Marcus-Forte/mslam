#include "mslam/slam/SlamPipeline.hh"

#include "mslam/map/ConsolidateClouds.hh"
#include "mslam/slam/ScanTiming.hh"
#include "mslam/slam/StageTimer.hh"
#include "mslam/slam/Transform.hh"

#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

// The mode switch, the control requests and the status are in
// SlamPipelineModes.cc.

namespace mslam {

namespace {

// Scans registered with the IMU in either fusion mode.
std::size_t imuPathScans(const RegistrationStats &stats) {
  return stats.imu_scans + stats.dead_reckoning_scans;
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
  if (localization) {
    startLocalization(*localization);
  } else {
    startMapping();
  }
}

void SlamPipeline::startMapping() {
  mode_segments_.push_back({SlamMode::Mapping, std::nullopt});
  output_.updateMode(SlamMode::Mapping);
  if (config_.strategy == SlamStrategy::PoseGraph) {
    startBackend();
    graph_->publishStatus();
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

std::unique_ptr<InitialAligner> SlamPipeline::makeAligner() const {
  return std::make_unique<InitialAligner>(
      InitialAlignerParameters::fromLocalization(config_.localization), logger_,
      config_.parameters.num_threads);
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
    aligner = makeAligner();
  }
  localization_.map_path = std::move(start.map_path);
  localization_.map_hash = std::move(start.map_hash);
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
  background_ = consolidateClouds(localizer_->map().chunks(),
                                  LocalizationMap::kMaxChunkPoints);
  logger_->info("Localization start: map {} points ({} published), state {}",
                localizer_->map().statistics().points_kept, points,
                toString(localizer_->state()));
  publishStatus();
}

const Eigen::Affine3d &SlamPipeline::mapFromOdom() const {
  static const Eigen::Affine3d kIdentity = Eigen::Affine3d::Identity();
  return graph_ ? graph_->mapFromOdom() : kIdentity;
}

Pose3D SlamPipeline::outputPose() const {
  if (!graph_ || !graph_->corrected()) {
    return slam_.getPose();
  }
  return toPose3D(graph_->mapFromOdom() * slam_.getTransform());
}

void SlamPipeline::publishPose() {
  if (localizer_) {
    // Tracking and Lost publish the estimator's pose (per IMU sample); the
    // other states the Localizer's: the prior, or the frozen last good pose.
    const LocalizerOutput out = localizer_->output();
    output_.updatePose(out.per_imu_sample ? outputPose() : toPose3D(out.pose));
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

// --- Steps of a scan -------------------------------------------------------

std::int64_t SlamPipeline::scanEndNs(const Scan &scan) const {
  return registrationTimeNs(scan, config_.preprocessor.points_per_second);
}

void SlamPipeline::noteScan(const Scan &scan) {
  if (!mode_segments_.empty() && !mode_segments_.back().start_ns) {
    mode_segments_.back().start_ns = scanEndNs(scan);
  }
}

void SlamPipeline::predictSample(const msensor::IMUData &imu) {
  const double delta_ms = (imu.header.timestamp - last_imu_time_ns_) * 1e-6;
  if (localizer_) {
    logger_->debug("Processing IMU @ {}, delta {} ms, seq nr {}",
                   imu.header.timestamp, delta_ms, imu.header.sequence_number);
  } else {
    logger_->debug("Processing IMU @ {}, delta {} ms, seq nr {}, "
                   "raw_acc=[{}, {}, {}], raw_gyro=[{}, {}, {}]",
                   imu.header.timestamp, delta_ms, imu.header.sequence_number,
                   imu.ax, imu.ay, imu.az, imu.gx, imu.gy, imu.gz);
  }
  last_imu_time_ns_ = imu.header.timestamp;
  {
    const StageTimer timer(timings_.predict);
    slam_.Predict(imu);
  }
  publishPose();
}

void SlamPipeline::predictWindow() {
  for (const auto &imu : window_.samples) {
    predictSample(imu);
  }
  if (window_.split.has_value()) {
    predictSample(*window_.split);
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

void SlamPipeline::preprocessScan(
    const Scan &scan, const std::vector<msensor::IMUData> &imu_samples,
    bool velocity_known) {
  const StageTimer timer(timings_.preprocess);
  if (!config_.preprocessor.deskew_translation) {
    preprocessor_.process(scan, imu_samples, filtered_scan_);
    return;
  }
  deskew_motion_ = makeDeskewMotion();
  if (!velocity_known) {
    deskew_motion_.translate = false;
  }
  preprocessor_.process(scan, imu_samples, deskew_motion_, filtered_scan_);
}

void SlamPipeline::updateEstimator() {
  const StageTimer timer(timings_.update);
  const auto imu_scans_before = imuPathScans(slam_.registrationStats());
  slam_.Update(filtered_scan_);
  previous_scan_used_imu_ =
      imuPathScans(slam_.registrationStats()) > imu_scans_before;
}

void SlamPipeline::publishTrust(std::size_t scan, std::int64_t stamp_ns) {
  output_.updateTrust(trust_monitor_.add(scan, stamp_ns, slam_.lastTrust()));
}

// --- Mapping ---------------------------------------------------------------

void SlamPipeline::processSyncedScan(const Scan &scan) {
  const std::size_t records = records_.size();
  if (localizer_) {
    processLocalizedScan(scan);
  } else {
    sync_.take(scan, window_);
    predictWindow();
    processScan(scan, window_.samples);
  }
  addImageScan(scan, records);
}

void SlamPipeline::addImageScan(const Scan &scan, std::size_t records) {
  KeyframeImages::ScanWindow window{
      .start_ns = static_cast<std::int64_t>(scan.header.timestamp),
      .end_ns = scanEndNs(scan),
      .keyframe = std::nullopt,
      .turn_rate = std::numeric_limits<double>::infinity()};
  if (!localizer_ && graph_ && records_.size() > records) {
    window.keyframe = finished_graph_.keyframes.size() +
                      static_cast<std::size_t>(records_.back().keyframe_id);
  }
  if (!window_.samples.empty()) {
    double sum = 0.0;
    for (const auto &imu : window_.samples) {
      sum += std::hypot(imu.gx, imu.gy, imu.gz);
    }
    window.turn_rate = sum / static_cast<double>(window_.samples.size());
  }
  keyframe_images_.addScan(window);
}

void SlamPipeline::processImu(const msensor::IMUData &imu) {
  if (localizer_) {
    throw std::logic_error(
        "SlamPipeline::processImu: in localization the Localizer decides when "
        "the estimator is predicted; use processSyncedScan()");
  }
  predictSample(imu);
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
  last_scan_tracked_ = !seeding();

  if (seeding()) {
    initScan(scan);
    return;
  }
  if (!config_.with_lidar) {
    return;
  }

  if (graph_) {
    const StageTimer timer(timings_.backend);
    applyBackendResult();
  }

  logger_->debug("Processing Lidar scan with {} points @ {}, seq nr {}",
                 scan.points.size(), scan.header.timestamp,
                 scan.header.sequence_number);
  preprocessScan(scan, imu_samples, /*velocity_known=*/true);
  logger_->debug("Preprocess: {} -> {} pts", scan.points.size(),
                 filtered_scan_.points.size());

  updateEstimator();
  publishTrust(timings_.scans, scanEndNs(scan));
  publishPose();
  mapScan(scan);

  // After mapScan(): this scan is still in the keyframe it was recorded in.
  if (graph_) {
    const StageTimer timer(timings_.backend);
    graph_->sealOriginIfDue();
  }
}

void SlamPipeline::initScan(const Scan &scan) {
  std::shared_ptr<Scan> filtered_scan;
  {
    const StageTimer timer(timings_.preprocess);
    filtered_scan = preprocessor_.filterNearCenter(scan);
  }

  PointCloud owned;
  if (graph_) {
    // Init scans sit in the sensor frame at the identity pose: they form the
    // first keyframe.
    const StageTimer timer(timings_.backend);
    owned =
        graph_->backend().onScan(scanEndNs(scan), Eigen::Affine3d::Identity(),
                                 filtered_scan->points, /*seed_scan=*/true);
  }
  // Before sealOpenKeyframe(): the last seed scan is still in keyframe 0.
  recordScan(scan, Eigen::Affine3d::Identity(), /*seed=*/true);
  {
    const StageTimer timer(timings_.map_insert);
    insertAndPublish(filtered_scan->points, graph_ ? &owned : nullptr);
  }
  ++init_scan_count_;
  previous_scan_used_imu_ = false;

  if (graph_ && init_scan_count_ == kInitScans) {
    // The seed scans, at the identity pose, are the origin keyframe: the
    // gauge, in the graph (and on screen) before the first registered scan.
    // The next scan opens keyframe 1. The result reaches the output at the
    // start of the next scan (at once when synchronous, a little later with
    // the worker), once.
    const StageTimer timer(timings_.backend);
    graph_->backend().sealOpenKeyframe(CloseReason::Seed);
  }

  if (logger_->should_log(spdlog::level::info)) {
    logger_->info("Init scan {}/{}. Map points: {}", init_scan_count_,
                  kInitScans, map_->getPointCloudRepresentation().size());
  }
  slam_.ResetImuPreintegration();
}

void SlamPipeline::mapScan(const Scan &scan) {
  // map_insert excludes the back end's share, which is counted as its own.
  std::chrono::nanoseconds elapsed{};
  std::chrono::nanoseconds in_backend{};
  {
    const StageTimer timer(elapsed);
    PointCloud owned;
    const Eigen::Affine3d T_odom_scan = slam_.getTransform();
    transformCloud(T_odom_scan, filtered_scan_.points);
    if (graph_) {
      // The points are in the odom frame now and insertAndPublish() consumes
      // them. The back end builds its mini maps from them.
      const StageTimer backend_timer(in_backend);
      owned = graph_->backend().onScan(scanEndNs(scan), T_odom_scan,
                                       filtered_scan_.points);
    }
    recordScan(scan, T_odom_scan, /*seed=*/false);
    insertAndPublish(filtered_scan_.points, graph_ ? &owned : nullptr);
  }
  timings_.backend += in_backend;
  timings_.map_insert += elapsed - in_backend;
}

void SlamPipeline::recordScan(const Scan &scan,
                              const Eigen::Affine3d &T_odom_scan, bool seed) {
  ScanRecord record;
  record.stamp_ns = scanEndNs(scan);
  record.T_odom_scan = T_odom_scan;
  record.keyframe_id =
      graph_ ? static_cast<std::int64_t>(graph_->backend().sealedKeyframes())
             : -1;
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

  if (graph_ && graph_->corrected()) {
    // The registration map stays in the odom frame; what is published is in
    // the map frame.
    transformCloud(graph_->mapFromOdom(), points);
    transformCloud(graph_->mapFromOdom(), map_increment);
  }
  segment_.points += map_increment.size();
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
    segment_.increments.push_back(shared);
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

void SlamPipeline::startBackend() {
  graph_ = std::make_unique<PoseGraphPublisher>(config_.pose_graph, logger_,
                                                output_, background_);
}

void SlamPipeline::applyBackendResult(bool force_resend) {
  if (graph_->applyLatestResult(force_resend)) {
    ++timings_.map_resends;
  }
}

void SlamPipeline::finish() {
  if (!graph_) {
    return;
  }
  const StageTimer timer(timings_.backend);
  graph_->backend().finish();
  // Everything is a keyframe now: re-send the map as the final keyframe clouds.
  applyBackendResult(true);
}

RunGraph SlamPipeline::runGraph() const {
  return runGraph(backendResult().get());
}

RunGraph SlamPipeline::runGraph(const PoseGraphResult *result) const {
  RunGraph graph = finished_graph_;
  if (result != nullptr) {
    appendGraph(graph, *result);
  }
  for (std::size_t i = 0; i < graph.keyframes.size(); ++i) {
    graph.keyframes[i].image = keyframe_images_.image(i);
  }
  return graph;
}

std::optional<RunSnapshot> SlamPipeline::snapshot() const {
  // One result for all three: the worker may publish another in between.
  std::shared_ptr<const PoseGraphResult> result;
  if (graph_) {
    result = graph_->backend().snapshot();
    if (!result) {
      return std::nullopt;
    }
  }
  return RunSnapshot{.trajectory = resolveTrajectory(records_, result.get()),
                     .graph = runGraph(result.get()),
                     .map = mapClouds(result.get())};
}

SlamPipeline::Clouds
SlamPipeline::mapClouds(const PoseGraphResult *result) const {
  Clouds clouds = background_;
  const Clouds &segment =
      result != nullptr ? result->map_clouds : segment_.increments;
  clouds.insert(clouds.end(), segment.begin(), segment.end());
  return clouds;
}

// --- Reset -----------------------------------------------------------------

void SlamPipeline::reset() {
  const bool was_localizing = localizer_ != nullptr;
  if (was_localizing) {
    // The released map is cleared below: it is the mapping run's empty map.
    releaseLocalizer("reset");
  }
  // The map is gone, also after a switch back to mapping: a saved run must not
  // name it.
  localization_ = {};
  resetEstimator();
  resetPoseGraph();
  resetHistory();
  trust_monitor_.reset();
  output_.updateTrust(std::nullopt);
  output_.reset();
  if (was_localizing) {
    output_.updateMode(SlamMode::Mapping);
    publishStatus();
  }
  publishPose();
  logger_->info("SLAM reset{}: pose, map and scan records cleared",
                was_localizing ? " (back to mapping, the map is dropped)" : "");
}

void SlamPipeline::resetEstimator() {
  sync_.clear();
  if (imu_to_lidar_) {
    imu_to_lidar_->reset();
  }
  previous_scan_used_imu_ = false;
  slam_.ResetPose();
  map_->clear();
}

void SlamPipeline::resetPoseGraph() {
  if (graph_) {
    graph_->reset();
  } else if (config_.strategy == SlamStrategy::PoseGraph) {
    // Came from a localization start: no back end was ever made.
    startBackend();
    graph_->publishStatus();
  }
  // No seed scans run again, so nothing else would seal the origin keyframe.
  if (graph_) {
    graph_->sealOriginAfter(kInitScans);
  }
}

void SlamPipeline::resetHistory() {
  records_.clear();
  // The map is gone, the background with it, and the run starts over in
  // mapping (from localization too; no seed scans, see init_scan_count_).
  background_.clear();
  segment_ = {};
  finished_graph_ = {};
  keyframe_images_.clear();
  mode_segments_.assign(1, ModeSegment{SlamMode::Mapping, std::nullopt});
}

// --- Localization ----------------------------------------------------------
//
// The methods below run only with a Localizer; the mapping code above never
// reaches them and they never write the map (it is frozen: a stray write
// throws).

void SlamPipeline::processLocalizedScan(const Scan &scan) {
  ++timings_.scans;
  noteScan(scan);
  last_scan_tracked_ = false;
  // Always, or the synchronizer's queue overflows during a long initialization.
  sync_.take(scan, window_);
  const auto end_ns = static_cast<std::uint64_t>(scanEndNs(scan));

  if (localizer_->wantsScan() && !initializeLocalized(scan, end_ns)) {
    return;
  }
  trackLocalized(scan, end_ns);
}

bool SlamPipeline::initializeLocalized(const Scan &scan, std::uint64_t end_ns) {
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
  }
  const LocalizerDecision decision = localizer_->onScan(
      window_.samples, initializing ? filtered_scan_.points : kNoPoints,
      end_ns);
  if (decision.outcome == LocalizerOutcome::Accepted) {
    slam_.resetTo(decision.pose, decision.reset_stamp_ns);
    previous_scan_used_imu_ = false;
    localization_.accepted_scan = timings_.scans;
  }
  if (decision.outcome != LocalizerOutcome::Confirmed) {
    if (!initializing) {
      preprocessLocalized(scan);
    }
    publishLocalizedScan();
    publishStatus();
    return false;
  }
  // The sensor was still across the alignment: the window's scans have a pose
  // each, written now, and this scan is registered like any other.
  localization_.confirmed_scan = timings_.scans;
  for (const std::uint64_t stamp : decision.window_stamps) {
    ScanRecord record;
    record.stamp_ns = static_cast<std::int64_t>(stamp);
    record.T_odom_scan = decision.pose;
    records_.push_back(record);
  }
  return true;
}

void SlamPipeline::trackLocalized(const Scan &scan, std::uint64_t end_ns) {
  // The normal path of a scan, without insertion, pruning, back end or map
  // increment.
  predictWindow();
  preprocessLocalized(scan);
  updateEstimator();

  const Eigen::Affine3d estimate = slam_.getTransform();
  localization_.tracking_fit = slam_.lastFit();
  localizer_->onTracked(slam_.lastFit(), estimate, end_ns);
  last_scan_tracked_ = localizer_->lastScanTracked();
  if (last_scan_tracked_ &&
      localizer_->state() == LocalizationState::Tracking) {
    publishTrust(timings_.scans, static_cast<std::int64_t>(end_ns));
  }
  if (last_scan_tracked_) {
    recordScan(scan, estimate, /*seed=*/false);
  }
  publishLocalizedScan();
  publishStatus();
}

void SlamPipeline::preprocessLocalized(const Scan &scan) {
  // Initializing (and the scans ignored while waiting) deskew rotation-only,
  // whatever previous_scan_used_imu_ says: no velocity is known there, the
  // estimator was not predicted since its reset. The flag is false after
  // reset() and an acceptance, but not after setPose(): the last tracked scan
  // left it true, and without this guard the new window would be sheared by a
  // stale velocity (SlamPipelineLocalization.
  // ASetPoseFromTrackingDeskewsTheNextWindowRotationOnly).
  const LocalizationState state = localizer_->state();
  preprocessScan(scan, window_.samples,
                 state != LocalizationState::Initializing &&
                     state != LocalizationState::WaitingForPose);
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

void SlamPipeline::releaseLocalizer(std::string_view caller) {
  const std::shared_ptr<VoxelHashMap> released = localizer_->releaseMap();
  if (static_cast<const IMap *>(released.get()) != map_.get()) {
    throw std::logic_error("SlamPipeline::" + std::string(caller) +
                           ": the registration map is not the frozen map");
  }
  localizer_.reset();
  last_scan_tracked_ = false;
}

} // namespace mslam
