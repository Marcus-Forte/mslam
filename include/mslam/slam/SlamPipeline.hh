#pragma once

#include "mslam/config/IConfig.hh"
#include "mslam/map/IMap.hh"
#include "mslam/map/LocalizationMap.hh"
#include "mslam/slam/ConfidenceMonitor.hh"
#include "mslam/slam/ImuExtrinsic.hh"
#include "mslam/slam/ImuScanSync.hh"
#include "mslam/slam/Preprocessor.hh"
#include "mslam/slam/ScanTrajectory.hh"
#include "mslam/slam/Slam.hh"
#include "mslam/slam/SlamOutput.hh"
#include "mslam/slam/localization/InitialAligner.hh"
#include "mslam/slam/localization/Localizer.hh"
#include "mslam/slam/posegraph/PoseGraphBackend.hh"

#include <chrono>
#include <cstddef>
#include <memory>
#include <optional>
#include <spdlog/logger.h>
#include <string>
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
 * what each publishes. Mapping is untouched by it.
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

  /// Switches between mapping and localization at runtime. Call it from the
  /// owner thread between two scans (never inside processSyncedScan()); it is
  /// applied at once and does not stop anything. The caller of an RPC queues
  /// the request and calls this between scans, latest wins.
  ///
  /// Refused, with nothing changed, when the IMU or the LiDAR is off; to
  /// localization while the map is still seeding (the first kInitScans scans)
  /// or when nothing has been published yet; to mapping unless the Localizer is
  /// Tracking with its acceptance confirmed (Initializing, Lost and
  /// WaitingForPose have no trustworthy pose).
  ///
  /// mapping to localization: the pose-graph back end is finished (the open
  /// keyframe sealed, the worker drained, its result applied; the map is
  /// re-sent only if the drain moved it), the scan records so far are fixed
  /// into map-frame rows, the estimator moves into the map frame
  /// (Slam::changeFrame) and registers against a frozen LocalizationMap built
  /// from what was published (the pose graph's keyframe clouds, or every
  /// increment, plus the background), and the Localizer starts in Tracking at
  /// the current pose. Nothing is re-published.
  ///
  /// localization to mapping: the frozen map is unfrozen and becomes the
  /// registration map, the current frame the odom frame; with the pose graph a
  /// fresh back end starts at the current pose, a new keyframe epoch begins
  /// (ISlamOutput::resetKeyframes()) and the clouds published so far are sent
  /// as fixed background keyframes. No seeding.
  ModeChange setMode(SlamMode mode);

  /// A control request, by its id (ISlamControl): what the runner calls between
  /// two scans. Each records its outcome in the status (published through
  /// ISlamOutput::updateLocalizationStatus()) and returns it.
  ///
  /// setPose(): localization only (refused in mapping). From any state the
  /// Localizer returns to Initializing with @p hint as its only hint, an empty
  /// window and no last good pose; the estimator is not touched until the next
  /// acceptance. @p has_z false: the hint's z is replaced by the pose's
  /// current z (the Localizer's output pose: the prior while Initializing, the
  /// estimate while Tracking or Lost, the frozen pose while waiting). The
  /// window deskews rotation-only whatever the previous scan was (see
  /// preprocessLocalized()). The current episode answers @p request_id from
  /// here on (LocalizationStatus::episode_request_id). Refused (nothing
  /// changed) in mapping and for a hint isValidHint() refuses; the outcome of
  /// the alignment itself comes later, in the status.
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
  std::size_t backgroundKeyframes() const { return keyframe_offset_; }

  /// Queues an IMU sample for the scan whose window it falls in. Ignored when
  /// the IMU is disabled. With `imu_extrinsic` in the config the sample is
  /// first converted to the LiDAR frame (ImuToLidar); without it, it is queued
  /// as it is.
  void pushImu(const msensor::IMUData &imu);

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
  /// pose-graph back end (a fresh one if the strategy is pose graph), the
  /// background, the records and the confidence are cleared and the output is
  /// told to reset, so every viewer's map and keyframe streams start a new
  /// epoch. In localization this leaves it: the Localizer and the frozen map
  /// are dropped, and the pipeline is in mapping (publishing the mode and a
  /// status) with an empty map. No seed scans are run again; with the pose
  /// graph the origin keyframe is instead sealed after the first kInitScans
  /// scans (if the motion has not sealed it before), so that a still sensor's
  /// map is published. To keep the map and look for the pose again, use
  /// setPose().
  void reset();

  /// End of a recording (pose-graph strategy; a no-op for odometry): seals the
  /// open keyframe, waits for the back end to drain and publishes its final
  /// result, re-sending the map as the keyframe clouds of that result. Call it
  /// from the SLAM thread.
  void finish();

  /// The back end's latest result; null for the odometry strategy.
  std::shared_ptr<const PoseGraphResult> backendResult() const {
    return backend_ ? backend_->latestResult() : nullptr;
  }
  /// Correction of the odom frame into the map frame (identity for odometry).
  const Eigen::Affine3d &mapFromOdom() const { return T_map_odom_; }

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
    return localization_map_path_;
  }
  const std::string &localizationMapHash() const {
    return localization_map_hash_;
  }
  /// Localization: the number of scans processed (timings().scans, so the
  /// first scan is 1) when the last initialization was accepted, and when its
  /// acceptance was confirmed (the next scan, still). None before.
  std::optional<std::size_t> localizationAcceptedScan() const {
    return accepted_scan_;
  }
  std::optional<std::size_t> localizationConfirmedScan() const {
    return confirmed_scan_;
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

  /// The monitor of the confidence of the registered scans
  /// (Slam::lastConfidence() after each Update; mapping: every scan but the
  /// seeds; localization: the scans that end in Tracking, not the Initializing
  /// window or Lost scans), which logs it and keeps bounded run statistics
  /// (ConfidenceMonitor). Never cleared, not even by reset(): the run summary
  /// covers the whole run. Every scan's full status goes to the output
  /// (ISlamOutput::updateConfidence), which is where a caller that needs all
  /// of them (bench_slam, tests) collects them.
  const ConfidenceMonitor &confidenceMonitor() const {
    return confidence_monitor_;
  }

private:
  void initScan(const Scan &scan);
  /// Adds the points (already in the map frame) to the maps and publishes
  /// them. @p points is consumed: ownership goes to the output. @p owned
  /// (pose-graph strategy; odom frame, consumed) is what is published as the
  /// map increment instead of the registration map's own increment, so the
  /// published map has each voxel once.
  void insertAndPublish(PointCloud &points, PointCloud *owned = nullptr);
  /// Bound the registration map around the current pose.
  void pruneMap();
  /// Pose-graph strategy: takes the back end's latest result, keeps its
  /// T_map_odom and re-sends the map when an optimization made it stale.
  void applyBackendResult(bool force_resend = false);
  /// Pose-graph strategy: a new back end, and the bookkeeping below at its
  /// first result (no keyframe sent, no correction).
  void startBackend();
  void syncBackendBookkeeping();
  /// GraphStatus{PoseGraph, graph_version of the applied result}.
  void publishGraphStatus();
  void resendMap(const PoseGraphResult &result);
  /// Turns the pose-graph records into fixed map-frame rows (keyframe -1).
  void fixRecords(const PoseGraphResult *result);
  ModeChange switchToLocalization();
  ModeChange switchToMapping();
  /// Opens the pending mode segment with the registration time of @p scan.
  void noteScan(const Scan &scan);
  /// Merges runs of small clouds (in order) into chunks of at most
  /// LocalizationMap::kMaxChunkPoints points; empty and null clouds drop out.
  static std::vector<std::shared_ptr<const PointCloud>>
  consolidate(const std::vector<std::shared_ptr<const PointCloud>> &clouds);
  /// Refreshes status_ from the Localizer and the request history and hands it
  /// to the output.
  void publishStatus();
  /// Ends a request: last_request, the recent list, a status.
  RequestOutcome endRequest(RequestOutcome outcome);
  /// The pose the output gets: the odom pose, corrected by T_map_odom.
  Pose3D outputPose() const;
  /// Hands the scan's confidence to the monitor and the status to the output
  /// (@p scan: the pipeline's scan number; @p stamp_ns: its registration time).
  void publishConfidence(std::size_t scan, std::int64_t stamp_ns);
  /// Clears the published confidence (a reset).
  void clearConfidence();
  /// Appends to records_. @p keyframe_id is the back end's sealed count right
  /// after it was given the scan (the scan went into that keyframe: the builder
  /// seals the old one before it adds the scan), -1 without a back end.
  void recordScan(const Scan &scan, const Eigen::Affine3d &T_odom_scan,
                  bool seed);
  /// The motion of the sensor over the scan about to be preprocessed
  /// (`deskew_translation` on): gyro bias and velocity of the state, which
  /// after the scan's IMU window and its split sample is the IMU prediction at
  /// the scan end.
  DeskewMotion makeDeskewMotion() const;

  // Localization (localizer_ is null in mapping, and none of this is used).
  // Each method is what the entry point of the same name dispatches to.
  void startLocalization(LocalizationStart &start);
  void processLocalizedScan(const Scan &scan);
  /// The prediction of one IMU sample, as processImu() does it.
  void predictLocalized(const msensor::IMUData &imu);
  /// The preprocessing of processScan(), into filtered_scan_.
  void preprocessLocalized(const Scan &scan);
  /// The pose and the one transformed scan of the scan just processed, from
  /// the Localizer's output().
  void publishLocalizedScan();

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
  /// The warning's and the window's localizability gates are the localization
  /// start's (config `localization.init_min_*_information`, their defaults
  /// when the block is absent), in every mode.
  ConfidenceMonitor confidence_monitor_{
      logger_,
      LocalizabilityGates{config_.localization.init_min_translation_information,
                          config_.localization.init_min_rotation_information}};
  /// What updateConfidence() was last given (both parts empty after a reset).
  ConfidenceStatus confidence_status_;

  // Localization.
  std::unique_ptr<Localizer> localizer_;
  std::string localization_map_path_;
  std::string localization_map_hash_;
  std::optional<std::size_t> accepted_scan_;
  std::optional<std::size_t> confirmed_scan_;
  /// The id of the request whose hint the Localizer's episode came from (0:
  /// the start hints); the status copies it.
  std::uint64_t episode_request_id_ = 0;
  /// The fit of the last scan registered in localization (Tracking or Lost).
  RegistrationFit tracking_fit_;
  /// What publishStatus() hands out; the request history lives in it.
  LocalizationStatus status_;

  // Runtime switch. background_: see backgroundClouds(). segment_increments_:
  // the non-empty increments published by this mapping segment with the
  // odometry strategy (shared, no copy: the server keeps the same objects);
  // with the pose graph the result's map_clouds play that role.
  // segment_points_ counts the points the segment published, to refuse a
  // freeze of nothing. keyframe_offset_: see backgroundKeyframes().
  std::vector<std::shared_ptr<const PointCloud>> background_;
  std::vector<std::shared_ptr<const PointCloud>> segment_increments_;
  std::size_t segment_points_ = 0;
  std::size_t keyframe_offset_ = 0;
  std::vector<ModeSegment> mode_segments_;

  // Pose-graph strategy (backend_ is null for odometry, and then none of the
  // rest is used).
  std::unique_ptr<PoseGraphBackend> backend_;
  std::shared_ptr<const PoseGraphResult> applied_result_;
  Eigen::Affine3d T_map_odom_ = Eigen::Affine3d::Identity();
  bool corrected_ = false; ///< T_map_odom_ is not the identity
  std::uint64_t published_map_version_ = 0;
  /// Keyframes whose cloud the output holds since the last re-send, and how
  /// many had been sealed then (the worker may still have been behind: their
  /// scans were wiped by the re-send and come back with later results).
  std::size_t resent_keyframes_ = 0;
  std::size_t resent_sealed_ = 0;
  /// Keyframes given to the output with addKeyframe() since the last reset, and
  /// the map_version whose poses it was last given.
  std::size_t keyframes_sent_ = 0;
  std::uint64_t keyframe_poses_map_version_ = 0;
  /// Scans left until reset() wants the origin keyframe sealed; 0: none
  /// pending. Seed scans do not count.
  int origin_seal_countdown_ = 0;
};

} // namespace mslam
