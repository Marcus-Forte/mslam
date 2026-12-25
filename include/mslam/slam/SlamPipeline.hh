#pragma once

#include "mslam/config/Configuration.hh"
#include "mslam/map/IMap.hh"
#include "mslam/map/LocalizationMap.hh"
#include "mslam/slam/ImuExtrinsic.hh"
#include "mslam/slam/ImuScanSync.hh"
#include "mslam/slam/KeyframeImages.hh"
#include "mslam/slam/Preprocessor.hh"
#include "mslam/slam/RunGraph.hh"
#include "mslam/slam/ScanTrajectory.hh"
#include "mslam/slam/Slam.hh"
#include "mslam/slam/SlamOutput.hh"
#include "mslam/slam/TrustMonitor.hh"
#include "mslam/slam/localization/InitialAligner.hh"
#include "mslam/slam/localization/Localizer.hh"
#include "mslam/slam/posegraph/PoseGraphPublisher.hh"

#include <chrono>
#include <cstddef>
#include <memory>
#include <optional>
#include <spdlog/logger.h>
#include <string>
#include <string_view>
#include <vector>

namespace mslam {

/// Wall-clock time spent in each stage of the pipeline, accumulated over all
/// the processed scans.
struct StageTimings {
  std::chrono::nanoseconds predict{};    ///< IMU dead reckoning (all samples)
  std::chrono::nanoseconds preprocess{}; ///< deskew + filters
  std::chrono::nanoseconds update{};     ///< scan-to-map registration
  std::chrono::nanoseconds map_insert{}; ///< transform + map insertion
  /// Pose-graph strategy only: SLAM-thread time in the back end (handing it the
  /// scan, reading its result, re-sending the map).
  std::chrono::nanoseconds backend{};
  /// setMode(): the time of the switches (the frozen map's build included).
  std::chrono::nanoseconds mode_switch{};
  std::size_t map_resends = 0; ///< times the whole map was re-sent
  std::size_t scans = 0;       ///< scans processed
};

/// What setMode() did.
struct ModeChange {
  enum class Result {
    Switched, ///< the pipeline is in the requested mode now
    NoOp,     ///< it already was
    Refused,  ///< nothing changed; see reason
  };
  Result result = Result::NoOp;
  SlamMode mode = SlamMode::Mapping; ///< the mode the pipeline is in after
  std::string reason;                ///< why it was refused; else empty
  /// A switch to localization builds the frozen map synchronously on the
  /// calling thread: its time, and the points and voxels it holds (0 for the
  /// other results).
  double build_ms = 0.0;
  std::size_t map_points = 0;
  std::size_t map_voxels = 0;

  bool switched() const { return result == Result::Switched; }
  bool refused() const { return result == Result::Refused; }
};

/**
 * @brief What a localization start hands to the pipeline (`slam.mode`
 * localization), besides the Slam it is constructed with.
 *
 * The Slam must have been constructed with `map.registrationMap()`: the
 * frozen fine map is the registration map, and the pipeline throws when it is
 * another object. The map is moved into the pipeline's Localizer.
 */
struct LocalizationStart {
  LocalizationMap map; ///< the frozen fine map and its coarse companion
  /// Where the map came from and a hash of its file bytes (FNV-1a 64, not
  /// cryptographic: it tells which file a trajectory was made against). Only
  /// reported (TUM header, status); either may be empty.
  std::string map_path;
  std::string map_hash;
  /// The hints Initializing tries, in order. Empty: startHints() of the
  /// config's `localization` block.
  std::vector<AlignmentHint> hints;
  /// The aligner. Null: the real InitialAligner of the config's `init_*` keys
  /// with `slam.num_threads` threads. Tests inject a scripted one.
  std::unique_ptr<IInitialAligner> aligner;
};

/// The run so far, all of one moment (SlamPipeline::snapshot()).
struct RunSnapshot {
  std::vector<StampedPose> trajectory; ///< one row per scan record
  RunGraph graph;                      ///< runGraph() with the open keyframe
  /// The map in the map frame: its clouds in order, shared.
  std::vector<std::shared_ptr<const PointCloud>> map;
};

/**
 * @brief The synchronous per-scan SLAM sequence, independent of where the
 * sensor data comes from.
 *
 * For one scan: predict with the IMU samples of the scan's time window,
 * preprocess the scan, register it against the map (Slam::Update), insert it
 * into the map(s) and publish the pose, the transformed scan and the map
 * increment. The first `kInitScans` scans only seed the map. The live
 * SlamRunner and the offline benchmark both drive this class, so they run the
 * same code.
 *
 * IMU samples and scans are paired by timestamp (ImuScanSynchronizer), not by
 * arrival: feed every sample to pushImu(), hold a scan until imuCovers() is
 * true (or give up waiting), then call processSyncedScan(). See docs/arch.md
 * for the time convention.
 *
 * Localization (`slam.mode` localization, a LocalizationStart): the same entry
 * points dispatch at their top to the localization methods, which never write
 * the map. See "Localization" in docs/arch.md for the frames, the states and
 * what each publishes.
 *
 * Runtime switch (setMode()): mapping becomes localization in the frame the
 * session published (the frozen map is built from the published clouds and the
 * estimator moves into the map frame), and localization becomes mapping on the
 * same map. See "Switching modes" in docs/arch.md.
 *
 * Not thread-safe: use it from one thread.
 */
class SlamPipeline {
public:
  /// Scans that only seed the map before registration starts.
  static constexpr int kInitScans = 10;

  /// @param slam The estimator; its map is the registration map.
  /// @param localization Set exactly when `config.mode` is localization.
  /// \throws std::invalid_argument before anything is published: for a
  ///         localization mode without a LocalizationStart, a LocalizationStart
  ///         with the mapping mode, a localization start without the IMU or the
  ///         LiDAR, or a Slam whose map is not the LocalizationMap's fine map
  ///         (use `localization.map.registrationMap()`); and what the Localizer
  ///         refuses (a map without a coarse map, a bad hint list, a zero
  ///         count).
  SlamPipeline(Slam &slam, const SlamConfiguration &config,
               std::shared_ptr<spdlog::logger> logger, ISlamOutput &output,
               std::optional<LocalizationStart> localization = std::nullopt);

  /// Switches between mapping and localization. Call it from the owner thread
  /// between two scans (never inside processSyncedScan()); it is applied at
  /// once and stops nothing.
  ///
  /// Refused, with nothing changed, when the IMU or the LiDAR is off; to
  /// localization while the first kInitScans scans seed the map or when
  /// nothing has been published; to mapping unless the Localizer is Tracking
  /// with its acceptance confirmed.
  ///
  /// To localization: the pose-graph back end is finished and released, the
  /// scan records so far become fixed map-frame rows, and the estimator moves
  /// into the map frame and tracks, from the current pose, in a frozen map
  /// built from what was published. Nothing is re-published.
  ///
  /// To mapping: the frozen map becomes the registration map and the current
  /// frame the odom frame, without seeding. With the pose graph a fresh back
  /// end starts at the current pose, and a new keyframe epoch begins with the
  /// clouds published so far as fixed background keyframes.
  ///
  /// docs/arch.md, "Switching modes".
  ModeChange setMode(SlamMode mode);

  /// A control request, by its id (ISlamControl): what the runner calls
  /// between two scans. Each records its outcome in the status (published
  /// through ISlamOutput::updateLocalizationStatus()) and returns it.
  ///
  /// setPose(): localization only, and only for a hint isValidHint() accepts;
  /// else refused, with nothing changed. From any state the Localizer returns
  /// to Initializing with @p hint as its only hint; the estimator is not
  /// touched until the next acceptance. @p has_z false: the z of the pose the
  /// Localizer shows now replaces the hint's. The episode answers
  /// @p request_id from here on (LocalizationStatus::episode_request_id); the
  /// outcome of the alignment comes later, in the status.
  RequestOutcome setPose(const AlignmentHint &hint, bool has_z = true,
                         std::uint64_t request_id = 0);
  /// setMode() as request @p request_id: Switched is Applied, NoOp is NoOp and
  /// Refused carries the reason.
  RequestOutcome applyModeRequest(std::uint64_t request_id, SlamMode mode);
  /// Records that request @p id of @p kind was replaced by a newer one and
  /// never ran.
  void noteSuperseded(std::uint64_t id, RequestKind kind);
  /// The status as last published (see
  /// ISlamOutput::updateLocalizationStatus()).
  const LocalizationStatus &localizationStatus() const { return status_; }

  /// The mode the pipeline runs in now.
  SlamMode mode() const {
    return localizer_ ? SlamMode::Localization : SlamMode::Mapping;
  }
  /// The stretches of the run in each mode, in order; the first is the start
  /// mode. Cleared by reset().
  const std::vector<ModeSegment> &modeSegments() const {
    return mode_segments_;
  }
  /// The clouds published before the current mapping segment, in the map frame
  /// (the loaded map's chunks, or what an earlier segment published): the
  /// background a switch to localization freezes with the new clouds, and what
  /// a pose-graph re-send publishes first. In localization it is the whole
  /// published map.
  const std::vector<std::shared_ptr<const PointCloud>> &
  backgroundClouds() const {
    return background_;
  }
  /// Number of keyframes the output got for the background (0 without a
  /// switch to mapping with the pose graph): the offset of the back end's
  /// keyframe ids on the output side. GraphStatus::keyframes and the records
  /// stay the back end's own.
  std::size_t backgroundKeyframes() const {
    return graph_ ? graph_->backgroundKeyframes() : 0;
  }

  /// Queues an IMU sample for the scan whose window it falls in. Ignored when
  /// the IMU is disabled. With `imu_extrinsic` in the config the sample is
  /// first converted to the LiDAR frame (ImuToLidar); without it, it is queued
  /// as it is.
  void pushImu(const msensor::IMUData &imu);

  /// A camera frame (never null), for the image of the keyframe whose scans it
  /// was taken during; in any order with the scans (KeyframeImages). It never
  /// moves a pose.
  void pushFrame(std::shared_ptr<const msensor::CameraFrame> frame) {
    keyframe_images_.addFrame(std::move(frame));
  }
  /// The frames pushed since the start or the last reset(), matched against the
  /// scans given to processSyncedScan().
  const KeyframeImages &keyframeImages() const { return keyframe_images_; }

  /// True if the IMU stream has reached the end of @p scan, i.e. the scan's
  /// window is complete. Always true when the IMU is disabled or the
  /// preprocessor has no `points_per_second` (no scan end to wait for).
  bool imuCovers(const Scan &scan) const { return sync_.covers(scan); }

  /// Processes one scan with its own IMU window: integrates the queued
  /// samples with `timestamp <= t_end` (plus the split sample that lands the
  /// state exactly on `t_end`), then registers the scan. Call it when
  /// imuCovers() holds; if the caller gave up waiting it still works, with the
  /// samples that have arrived (the estimator then falls back to LiDAR-only
  /// registration if none did).
  ///
  /// In localization the scan goes through the Localizer's state: every scan
  /// takes its window from the synchronizer, publishes exactly one transformed
  /// scan and never a map increment (docs/arch.md, "Localization").
  void processSyncedScan(const Scan &scan);

  /// Processes one IMU sample (prediction) and publishes the pose. Low-level:
  /// bypasses the synchroniser. \throws std::logic_error in localization, where
  /// the Localizer decides when the estimator may be predicted.
  void processImu(const msensor::IMUData &imu);

  /// Processes one scan. @p imu_samples are the samples already given to
  /// processImu() for this scan's window; deskewing uses them. Low-level:
  /// bypasses the synchroniser. \throws std::logic_error in localization, which
  /// only takes scans through processSyncedScan().
  void processScan(const Scan &scan,
                   const std::vector<msensor::IMUData> &imu_samples);

  /// Starts the run over, in any mode: the pose, the IMU state, the map, the
  /// pose-graph back end, the background, the records and the trust are
  /// cleared and the output is told to reset, so every viewer's streams start a
  /// new epoch. In localization the Localizer and the frozen map are dropped
  /// and the pipeline is in mapping with an empty map (to keep the map and look
  /// for the pose again, use setPose()). No seed scans are run again; with the
  /// pose graph the origin keyframe is instead sealed after kInitScans scans,
  /// if the motion has not sealed it before.
  void reset();

  /// End of a recording (pose-graph strategy; a no-op for odometry): seals the
  /// open keyframe, waits for the back end to drain and publishes its final
  /// result, re-sending the map as the keyframe clouds of that result. Call it
  /// from the SLAM thread.
  void finish();

  /// The back end's latest result; null for the odometry strategy.
  std::shared_ptr<const PoseGraphResult> backendResult() const {
    return graph_ ? graph_->backend().latestResult() : nullptr;
  }
  /// The keyframes and edges of the run since the start or the last reset(),
  /// over all its mapping segments: those of the segments a switch to
  /// localization ended, then the current back end's latest result. Final
  /// after finish(). Empty for the odometry strategy. The clouds and images are
  /// shared.
  RunGraph runGraph() const;
  /// What finish() would leave to save, without finishing, changing or waiting
  /// for anything; it differs from that only when the loop check of the open
  /// keyframe would find a loop. nullopt while the back end is behind.
  std::optional<RunSnapshot> snapshot() const;
  /// Correction of the odom frame into the map frame (identity for odometry).
  const Eigen::Affine3d &mapFromOdom() const;

  /// True while the next scan will only seed the map (one of the first
  /// kInitScans): it is inserted at the identity pose and not registered, so
  /// the state after it is not a registered pose. (False in localization,
  /// which seeds nothing.)
  bool seeding() const { return init_scan_count_ < kInitScans; }

  /// Whether the scan processed last has a pose of its own, i.e. a row of a
  /// trajectory file. Mapping: every scan but the first kInitScans seed scans
  /// (the state after a seed scan is not a registered pose). Localization:
  /// the scan was registered and ended in Tracking or Lost
  /// (Localizer::lastScanTracked()); the window scans of an accepted
  /// initialization get their rows at confirmation, from scanRecords() only.
  bool lastScanTracked() const { return last_scan_tracked_; }

  /// The localization state machine; null in mapping. For status, `bench_slam`
  /// and tests.
  const Localizer *localizer() const { return localizer_.get(); }
  /// The map file the localization start reported (LocalizationStart::map_path
  /// and map_hash); empty in mapping.
  const std::string &localizationMapPath() const {
    return localization_.map_path;
  }
  const std::string &localizationMapHash() const {
    return localization_.map_hash;
  }
  /// Localization: the number of scans processed (timings().scans, so the
  /// first scan is 1) when the last initialization was accepted, and when its
  /// acceptance was confirmed (the next scan, still). None before.
  std::optional<std::size_t> localizationAcceptedScan() const {
    return localization_.accepted_scan;
  }
  std::optional<std::size_t> localizationConfirmedScan() const {
    return localization_.confirmed_scan;
  }

  /// Publishes the current pose to the output. In localization, in the states
  /// other than Tracking and Lost, the Localizer's pose (the prior, or the
  /// frozen last good pose) instead of the estimator's.
  void publishPose();

  const StageTimings &timings() const { return timings_; }
  /// The preprocessing time by part (deskew, filter).
  const Preprocessor::Timings &preprocessTimings() const {
    return preprocessor_.timings();
  }
  const Preprocessor::Stats &preprocessStats() const {
    return preprocessor_.stats();
  }
  const ImuSyncStats &syncStats() const { return sync_.stats(); }

  /// The motion the last registered scan was deskewed with when
  /// `preprocessor.deskew_translation` is on (before the speed limit; a
  /// default-constructed one, rotation only, until then and when it is off).
  const DeskewMotion &lastDeskewMotion() const { return deskew_motion_; }

  /// One record per scan that reached the back-end step since construction or
  /// the last reset(), seed scans included: the odom pose given to the back
  /// end and the keyframe the scan went into. With the pose-graph result,
  /// resolveTrajectory() turns them into map-frame poses (call finish() first
  /// for the final ones). The records only grow, about 150 bytes per scan.
  /// Scans dropped before that step (LiDAR off) have none.
  const std::vector<ScanRecord> &scanRecords() const { return records_; }

  /// The monitor of the trust of the registered scans (Slam::lastTrust() after
  /// each Update; mapping: every scan but the seeds; localization: the scans
  /// that end in Tracking, not the Initializing window or Lost scans). Its run
  /// counters cover the whole run, reset() included. Every scan's value goes to
  /// the output (ISlamOutput::updateTrust).
  const TrustMonitor &trustMonitor() const { return trust_monitor_; }

private:
  using Clouds = PoseGraphPublisher::Clouds;

  /// What the localization runs leave behind, apart from the Localizer. A
  /// reset() restores the defaults.
  struct LocalizationRun {
    std::string map_path; ///< LocalizationStart::map_path and map_hash
    std::string map_hash;
    std::optional<std::size_t> accepted_scan;
    std::optional<std::size_t> confirmed_scan;
    /// The id of the request whose hint the Localizer's episode came from (0:
    /// the start hints); the status copies it.
    std::uint64_t episode_request_id = 0;
    /// The fit of the last scan registered in localization.
    RegistrationFit tracking_fit;
  };

  /// What the current mapping segment has published.
  struct Segment {
    /// The non-empty increments of the odometry strategy (shared, no copy: the
    /// server keeps the same objects); with the pose graph the result's
    /// map_clouds play that role.
    Clouds increments;
    /// Points published, to refuse a freeze of nothing.
    std::size_t points = 0;
  };

  /// The map in the map frame: the background, then the current segment's
  /// clouds, those of @p result with a back end (null: none).
  Clouds mapClouds(const PoseGraphResult *result) const;

  /// runGraph() with the current back end at @p result (null: none).
  RunGraph runGraph(const PoseGraphResult *result) const;

  /// Tells the keyframe images of @p scan, just processed; @p records: the
  /// records there were before it.
  void addImageScan(const Scan &scan, std::size_t records);

  // Construction.
  void startMapping();
  void startLocalization(LocalizationStart &start);
  std::unique_ptr<InitialAligner> makeAligner() const;

  // Steps of a scan, in either mode.
  /// The registration time of @p scan: the time of its last point.
  std::int64_t scanEndNs(const Scan &scan) const;
  /// Predicts the estimator with one sample and publishes the pose.
  void predictSample(const msensor::IMUData &imu);
  /// predictSample() for the samples of window_, then for its split sample.
  void predictWindow();
  /// Deskews and filters @p scan into filtered_scan_. @p velocity_known false:
  /// the deskew removes the rotation only, whatever the state says.
  void preprocessScan(const Scan &scan,
                      const std::vector<msensor::IMUData> &imu_samples,
                      bool velocity_known);
  /// The motion of the sensor over the scan about to be preprocessed
  /// (`deskew_translation` on): gyro bias and velocity of the state, which
  /// after the scan's IMU window and its split sample is the IMU prediction at
  /// the scan end.
  DeskewMotion makeDeskewMotion() const;
  /// Registers filtered_scan_ (Slam::Update).
  void updateEstimator();
  /// Hands the last registered scan (@p scan: the pipeline's scan number;
  /// @p stamp_ns: its registration time) to the monitor and its trust to the
  /// output.
  void publishTrust(std::size_t scan, std::int64_t stamp_ns);
  /// The pose the output gets: the odom pose, corrected by mapFromOdom().
  Pose3D outputPose() const;
  /// Opens the pending mode segment with the registration time of @p scan.
  void noteScan(const Scan &scan);

  // Mapping.
  void initScan(const Scan &scan);
  /// Moves the registered scan into the map: to the back end, the records, the
  /// registration map and the output.
  void mapScan(const Scan &scan);
  /// Appends to records_. With a back end the keyframe id is its sealed count
  /// right after it was given the scan (the scan went into that keyframe: the
  /// builder seals the old one before it adds the scan), else -1.
  void recordScan(const Scan &scan, const Eigen::Affine3d &T_odom_scan,
                  bool seed);
  /// Adds the points (already in the odom frame) to the registration map and
  /// publishes them in the map frame. @p points is consumed: ownership goes to
  /// the output. @p owned (pose-graph strategy; odom frame, consumed) is what
  /// is published as the map increment instead of the registration map's own
  /// increment, so the published map has each voxel once.
  void insertAndPublish(PointCloud &points, PointCloud *owned = nullptr);
  /// Bound the registration map around the current pose.
  void pruneMap();
  /// Pose-graph strategy: a new back end.
  void startBackend();
  /// Pose-graph strategy: publishes the back end's latest result and counts a
  /// re-send.
  void applyBackendResult(bool force_resend = false);

  // Localization (localizer_ is null in mapping). The map is frozen: nothing
  // here writes it.
  void processLocalizedScan(const Scan &scan);
  /// A scan the Localizer wants for itself (Initializing, the confirmation
  /// after an acceptance, WaitingForPose). Returns true when the acceptance was
  /// confirmed, so the scan is still to be tracked; false when it is done.
  bool initializeLocalized(const Scan &scan, std::uint64_t end_ns);
  /// Predicts, registers and records one scan (Tracking and Lost).
  void trackLocalized(const Scan &scan, std::uint64_t end_ns);
  void preprocessLocalized(const Scan &scan);
  /// The pose and the one transformed scan of the scan just processed, from
  /// the Localizer's output().
  void publishLocalizedScan();
  /// Takes the frozen map back from the Localizer (it is the registration map
  /// already, writable again) and drops the Localizer. @p caller names the
  /// entry point in the error.
  void releaseLocalizer(std::string_view caller);

  // Runtime switch (SlamPipelineModes.cc).
  ModeChange refuseModeSwitch(SlamMode requested, std::string reason);
  ModeChange switchToLocalization();
  /// Why there is nothing to freeze yet, or nullopt.
  std::optional<std::string> whyNotFreezable() const;
  /// A Localizer in a frozen map built from @p clouds.
  /// \throws std::invalid_argument if the map cannot be built.
  std::unique_ptr<Localizer> makeSwitchLocalizer(const Clouds &clouds) const;
  /// Makes @p localizer's map the registration map and starts tracking in it.
  /// @p result: the pose graph's final result, null for odometry. Cannot fail.
  void takeOverFrozenMap(std::unique_ptr<Localizer> localizer,
                         const PoseGraphResult *result, const Clouds &clouds);
  /// Turns the pose-graph records into fixed map-frame rows (keyframe -1).
  void fixRecords(const PoseGraphResult *result);
  ModeChange switchToMapping();

  // Requests and status (SlamPipelineModes.cc).
  RequestOutcome refuseSetPose(std::uint64_t request_id, std::string reason);
  /// Ends a request: the history, a status.
  RequestOutcome endRequest(RequestOutcome outcome);
  /// Refreshes status_ and hands it to the output.
  void publishStatus();

  // The parts of reset().
  void resetEstimator();
  void resetPoseGraph();
  void resetHistory();

  Slam &slam_;
  SlamConfiguration config_;
  std::shared_ptr<spdlog::logger> logger_;
  ISlamOutput &output_;
  std::shared_ptr<IMap> map_;
  Preprocessor preprocessor_;
  /// Set exactly when the config has an `imu_extrinsic`.
  std::optional<ImuToLidar> imu_to_lidar_;
  ImuScanSynchronizer sync_;
  ImuScanSynchronizer::Window window_;
  Scan filtered_scan_;
  int init_scan_count_ = 0;
  /// The previous registered scan went through the IMU path (preintegration or
  /// dead reckoning), so the state's velocity is an estimate and not the zero
  /// ResetImuPreintegration() leaves. False after the seed scans, a reset and a
  /// LiDAR-only scan.
  bool previous_scan_used_imu_ = false;
  DeskewMotion deskew_motion_;
  std::uint64_t last_imu_time_ns_ = 0;
  StageTimings timings_;
  std::vector<ScanRecord> records_;
  bool last_scan_tracked_ = false;
  /// Its structure gates are the localization start's (config
  /// `localization.init_min_*_information`, their defaults when the block is
  /// absent), in every mode.
  TrustMonitor trust_monitor_{
      logger_,
      StructureGates{config_.localization.init_min_translation_information,
                     config_.localization.init_min_rotation_information}};

  std::unique_ptr<Localizer> localizer_;
  LocalizationRun localization_;
  /// What publishStatus() hands out; the request history lives in it.
  LocalizationStatus status_;

  /// See backgroundClouds(). Declared before graph_, which reads it.
  Clouds background_;
  Segment segment_;
  std::vector<ModeSegment> mode_segments_;
  /// The graphs of the mapping segments that a switch to localization ended
  /// (runGraph()).
  RunGraph finished_graph_;
  /// The images of the run's keyframes, and the frames waiting for their scan.
  KeyframeImages keyframe_images_;

  /// Set only with the pose-graph strategy while mapping.
  std::unique_ptr<PoseGraphPublisher> graph_;
};

} // namespace mslam
