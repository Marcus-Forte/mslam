#pragma once

#include "mslam/common/Points.hh"
#include "mslam/config/Configuration.hh"
#include "mslam/map/LocalizationMap.hh"
#include "mslam/slam/LocalizationStatus.hh"
#include "mslam/slam/localization/InitialAligner.hh"
#include "mslam/slam/registration/IcpWorkspace.hh"

#include "msensor/interface/IImu.hh"

#include <Eigen/Dense>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <spdlog/logger.h>
#include <string_view>
#include <vector>

namespace mslam {

/// The hints a localization start tries, in order: the config's
/// `localization.initial_pose` with `initial_position_sigma` and
/// `initial_heading_sigma`. v1 has this one hint (the command line's
/// `--initial-pose` already replaced the config's value). Pure.
std::vector<AlignmentHint> startHints(const LocalizationParameters &parameters);

/// Two consecutive IMU samples farther apart than this (or going backwards)
/// break the stillness of a window: nothing shows that the sensor stayed still
/// across the gap. A constant, not a config key: the Mid360's IMU runs at about
/// 200 Hz and the synchronizer queue holds 5 s, so 100 ms is 20 missing
/// periods, long enough for a hand to move the sensor, short enough that a
/// scheduling hiccup is not mistaken for a stall.
inline constexpr std::uint64_t kMaxStillImuGapNs = 100'000'000;

/// What onScan() decided.
enum class LocalizerOutcome {
  Collecting,      ///< the scan joined the window; it is not full yet
  WindowRestarted, ///< the window was dropped (see WindowRestart); not a failed
                   ///< attempt
  Rejected,        ///< the window was aligned and not accepted; another follows
  Accepted,        ///< the window was aligned and accepted: state is Tracking
  GaveUp,          ///< out of attempts (or the search cannot be run): now
                   ///< WaitingForPose
  Confirmed,       ///< the first scan after an acceptance is still: the
                   ///< acceptance stands; write the window's rows, register
                   ///< the scan
  Ignored,         ///< WaitingForPose: the scan is not used
};
std::string_view toString(LocalizerOutcome outcome);

/// Why stillness could not be shown.
enum class WindowRestart {
  Motion, ///< still_motion_samples contiguous samples above a threshold
  ImuGap, ///< two consecutive samples more than kMaxStillImuGapNs apart (or
          ///< not increasing), also across the scan boundary
  NoImu,  ///< the scan brought no sample
};
std::string_view toString(WindowRestart restart);

/// The decision about one scan given to onScan(). Which fields mean something
/// is stated per outcome.
struct LocalizerDecision {
  LocalizerOutcome outcome = LocalizerOutcome::Ignored;

  /// WindowRestarted: why.
  WindowRestart restart = WindowRestart::Motion;
  /// WindowRestarted: the scan was the first one after an acceptance and the
  /// acceptance is discarded (the state is Initializing again, the scan is not
  /// registered, the accepted pose is dropped).
  bool acceptance_discarded = false;

  /// Collecting: scans in the window, this one included.
  unsigned window_scans = 0;

  /// Rejected, Accepted, GaveUp after an alignment: the number of the window
  /// (attempt n of `attempts`).
  unsigned attempt = 0;
  unsigned attempts = 0; ///< init_attempts
  /// The reason of the alignment that decided: Accepted, or the last hint's
  /// rejection. Set for Rejected, Accepted and GaveUp (GaveUp without an
  /// alignment, which cannot happen, would leave it TooFewPoints).
  AlignmentReason reason = AlignmentReason::TooFewPoints;
  /// Accepted: index in the hint list of the hint that was accepted.
  std::size_t hint_index = 0;

  /// Accepted and Confirmed: the sensor's pose in the map frame at the
  /// accepting scan's end.
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  /// Accepted: the stamp to give Slam::resetTo(): the end stamp of the
  /// accepting scan, where the estimator's IMU clock is put (the next
  /// prediction integrates from it). Not set for Confirmed.
  std::uint64_t reset_stamp_ns = 0;
  /// Confirmed only (empty for Accepted: the acceptance is provisional until
  /// the next scan shows the sensor still, and a discarded one writes and
  /// retracts nothing): the end stamps of every scan of the accepted window,
  /// in scan order, the accepting scan last. The sensor was still, so each
  /// gets a trajectory row at #pose, written now.
  std::vector<std::uint64_t> window_stamps;
};

/// What onTracked() did to the state.
enum class TrackTransition {
  None,
  EnteredLost, ///< lost_scans consecutive bad scans
  Recovered,   ///< recover_scans consecutive good scans in Lost
  TimedOut,    ///< Lost for longer than lost_timeout_s: now WaitingForPose
};
std::string_view toString(TrackTransition transition);

/// What to publish for the scan just processed (and until the next one): see
/// Localizer::output().
struct LocalizerOutput {
  LocalizationState state = LocalizationState::Initializing;
  /// The pose to publish and the pose at which the transformed scan goes.
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  bool lost = false; ///< Lost: the pose is flagged
  /// Tracking and Lost: the pose goes out per IMU sample, as in a normal run;
  /// otherwise once per scan.
  bool per_imu_sample = false;
};

/// Counters over the life of a Localizer (reset() and setPose() keep them).
struct LocalizerCounters {
  std::size_t windows_aligned = 0; ///< windows given to the aligner
  std::size_t restarts = 0;        ///< windows dropped for motion, gap, no IMU
  std::size_t accepted = 0;        ///< acceptances, discarded ones included
  std::size_t discarded_acceptances = 0;
  std::size_t gave_up = 0;
  std::size_t tracked_scans = 0; ///< scans given to onTracked()
  std::size_t lost_runs = 0;     ///< entries into Lost
  /// Scans that ended in Lost (the one that entered it counts, the one that
  /// recovered or timed out does not).
  std::size_t lost_scans = 0;
  std::size_t longest_lost_run = 0; ///< the most scans in one Lost run
};

/**
 * @brief The state machine of a localization run: Initializing, Tracking,
 * Lost and WaitingForPose, and the decisions between them.
 *
 * Pure: it holds the frozen map, the aligner and the parameters, takes the
 * scans' IMU samples, cloud and stamps and the fits, and says what happens.
 * It never touches Slam or the pipeline; the pipeline acts on its decisions
 * (docs/localization_history.md, Step 4d). No clock, no thread, no randomness:
 * time is the stamps it is given, so a replay gives the same decisions.
 *
 * One scan, as the pipeline dispatches it:
 * @code
 *   if (localizer.wantsScan()) {
 *     const auto d = localizer.onScan(imu, cloud, end_ns);
 *     // Collecting, WindowRestarted, Rejected, GaveUp, Ignored: nothing is
 *     //   registered; publish localizer.output().
 *     // Accepted (provisional, no row yet and lastScanTracked() false):
 *     //   slam.resetTo(d.pose, d.reset_stamp_ns); publish localizer.output().
 *     // WindowRestarted with acceptance_discarded: nothing was written;
 *     //   publish localizer.output().
 *     // Confirmed: write the rows of d.window_stamps at d.pose, then fall
 *     //   through and register the scan.
 *   }
 *   if (state is Tracking or Lost) { slam.Update(...);
 *     localizer.onTracked(slam.lastFit(), pose, end_ns); }
 * @endcode
 * and `lastScanTracked()` then says whether the scan has a pose row.
 *
 * The window of Initializing:
 * - A scan's samples are checked first. A sample is moving when the gyro's
 *   norm is above `still_max_gyro` or the distance of the scaled specific
 *   force's norm from g is above `still_max_accel_deviation`;
 *   `still_motion_samples` contiguous moving samples (across scans too) are
 *   motion. Motion, a gap (kMaxStillImuGapNs) or a scan without a sample
 *   drops the collected scans AND the scan itself, and is not a failed
 *   attempt. The next scan starts an empty window.
 * - `init_scans` scans, concatenated in scan order in the sensor frame, make a
 *   window. It is aligned at once against each hint in list order; the first
 *   Accepted wins and the whole window counts as one attempt. A rejected
 *   window is followed by an empty one; after `init_attempts` windows, the
 *   state is WaitingForPose. When every hint gave SearchTooLarge the search
 *   does not depend on the window (only on the hint's sigmas and the
 *   steps), so a new window cannot change it: straight to WaitingForPose.
 * - After an acceptance the state is Tracking, but the acceptance holds only if
 *   the first scan that follows (wantsScan() stays true until then) is still
 *   too, by the same checks: the alignment ran synchronously, and the sensor
 *   may have been moved while it ran. If not, the acceptance is discarded:
 *   Initializing with an empty window that starts after that scan, the
 *   attempt is not counted, and the last good pose is dropped again. The
 *   acceptance is provisional: the accepting scan has no row
 *   (lastScanTracked() is false) and the window's rows are handed out only by
 *   Confirmed, so a discarded acceptance leaves nothing to retract. The
 *   confirmed scan's own row is the normal one, counted by onTracked().
 *
 * The Lost hysteresis, on the fit of each tracked scan: bad is a fit with no
 * correspondences, a matched fraction below `lost_min_matched_fraction` or an
 * RMS above `lost_max_rms`. `lost_scans` consecutive bad scans (in Tracking)
 * enter Lost. In Lost a scan is good when matched >= `recover_min_matched_
 * fraction` and RMS <= `recover_max_rms`; `recover_scans` consecutive good ones
 * return to Tracking; a scan between the two gates keeps Lost and restarts the
 * count. A recovering scan wins over the timeout. Lost for more than
 * `lost_timeout_s`, from the stamp of the scan that entered it to the stamp of
 * the current one, ends in WaitingForPose. The last good pose is the estimate
 * of the last scan that was not bad (the accepted pose before any).
 * setPose() and reset() clear it: the operator says the sensor is elsewhere, or
 * the estimator starts afresh, so a WaitingForPose reached afterwards shows the
 * new prior, never a pose from before.
 *
 * Not thread-safe; one caller (the SLAM thread).
 */
class Localizer {
public:
  /**
   * @param map The frozen map and its coarse map (the aligner needs both).
   * @param aligner Does the global alignment.
   * @param parameters The `localization` block (init_*, still_*, lost_*,
   *        recover_*); `map`, `initial_pose` and the sigmas are not read: the
   *        hints come in @p start_hints.
   * @param start_hints The hints Initializing tries, in order, after a
   *        construction and a reset(). v1: one, the command line's, else the
   *        config's, else the identity.
   * @param imu_acceleration_scale The factor to m/s^2 of the accelerometer
   *        (`slam.imu_acceleration_scale`, applied as Slam::Predict does).
   * \throws std::invalid_argument for no aligner or logger, a map without a
   *         coarse map, an empty or invalid hint list (isValidHint()), a count
   *         of 0 (init_scans, init_attempts, still_motion_samples, lost_scans,
   *         recover_scans) or a scale that is not finite and > 0.
   */
  Localizer(LocalizationMap map, std::unique_ptr<IInitialAligner> aligner,
            const LocalizationParameters &parameters,
            std::vector<AlignmentHint> start_hints,
            double imu_acceleration_scale,
            std::shared_ptr<spdlog::logger> logger);

  // --- per scan -----------------------------------------------------------

  /// True when the next scan must go to onScan() before anything else:
  /// Initializing, the first scan after an acceptance, and WaitingForPose (to
  /// be ignored).
  bool wantsScan() const;

  /**
   * @brief One scan of Initializing (see the class comment), or the first
   * scan after an acceptance (Confirmed or WindowRestarted with
   * acceptance_discarded), or a scan of WaitingForPose (Ignored).
   *
   * @param imu The scan's IMU samples in time order, the ones
   *        ImuScanSynchronizer::take() returns (its split sample is not
   *        needed).
   * @param cloud The preprocessed scan in the sensor frame, as it goes into
   *        the registration (copied into the window).
   * @param end_ns The scan's end stamp (`t_end`).
   * \throws std::logic_error in Tracking or Lost when wantsScan() is false.
   */
  LocalizerDecision onScan(std::span<const msensor::IMUData> imu,
                           const PointCloud &cloud, std::uint64_t end_ns);

  /// After Slam::Update of a scan in Tracking or Lost (wantsScan() false):
  /// the fit it left (Slam::lastFit()), the estimated pose (map frame) and the
  /// scan's end stamp. May enter or leave Lost, or end in WaitingForPose.
  /// \throws std::logic_error in another state, or while wantsScan().
  TrackTransition onTracked(const RegistrationFit &fit,
                            const Eigen::Affine3d &estimate,
                            std::uint64_t end_ns);

  /// True when the scan last processed has a pose row from the normal path:
  /// onTracked() ended in Tracking or Lost. False for window scans, a
  /// restarted or rejected window's scans, the scan that gave up or timed out
  /// (WaitingForPose after it), ignored scans, and after setPose() or reset().
  /// Also false for the accepting scan and for the confirmed scan until its
  /// onTracked(): the acceptance is provisional, and the window's rows come
  /// with Confirmed.
  bool lastScanTracked() const { return last_scan_tracked_; }

  /// The mapping-to-localization switch: the pose is known, so no window and
  /// no confirmation. Any state; the state becomes Tracking at @p pose (a
  /// map-frame pose), which is also the last good pose, with the start hints
  /// and the counters as they were (a later reset() starts Initializing as
  /// after a construction). The acceptance fields stay empty: nothing was
  /// accepted.
  void startTracking(const Eigen::Affine3d &pose);

  // --- control -------------------------------------------------------------

  /// Any state, latest wins: the hint list becomes @p hint alone, and the
  /// state Initializing with an empty window and the attempts reset, the last
  /// good pose dropped (the operator says the sensor is elsewhere).
  /// \throws std::invalid_argument for a hint isValidHint() refuses; nothing
  ///         changes then.
  void setPose(const AlignmentHint &hint);

  /// Any state: Initializing with the start hints, an empty window and the
  /// attempts reset, the last good pose dropped (the estimator starts afresh).
  /// The map and the counters stay.
  void reset();

  // --- what to publish -----------------------------------------------------

  /// The pose and scan placement for the scan just processed (see
  /// LocalizerOutput):
  /// - Initializing: the prior: the first hint's position plus
  ///   rotationFromHeadingAndGravity(its heading, the mean specific force of
  ///   the window so far), constant (nothing is predicted). Level (roll = pitch
  ///   = 0) while the window has no sample or the helper refuses (the force has
  ///   no direction, or the x axis is near vertical).
  /// - Tracking, Lost: the estimate of onTracked() (the accepted pose before
  ///   the first one), Lost flagged; the pose goes out per IMU sample.
  /// - WaitingForPose: the last good pose, else the last prior, frozen. After
  ///   setPose() or reset() there is no last good pose until a new acceptance.
  LocalizerOutput output() const;

  // --- status --------------------------------------------------------------

  LocalizationState state() const { return state_; }
  /// Windows aligned (accepted or not, a discarded acceptance excepted) since
  /// the last setPose(), reset() or construction.
  unsigned attempts() const { return attempts_; }
  /// The last alignment of the last aligned window: the accepted one or the
  /// last hint's rejection; none before the first window.
  const std::optional<InitialAlignment> &lastAlignment() const {
    return last_alignment_;
  }
  /// The end stamp of the scan the current acceptance was made at; none while
  /// not tracking since an acceptance.
  std::optional<std::uint64_t> acceptedAtNs() const { return accepted_at_ns_; }
  const std::optional<Eigen::Affine3d> &lastGoodPose() const {
    return last_good_;
  }
  const LocalizerCounters &counters() const { return counters_; }
  const std::vector<AlignmentHint> &hints() const { return hints_; }

  /// The frozen map, for registering against it in Tracking.
  const LocalizationMap &map() const { return map_; }

  /// The localization-to-mapping switch: unfreezes the VoxelHashMap and hands
  /// it back (LocalizationMap::releaseForMapping()). The Localizer holds no
  /// map afterwards and must not be used again: destroy it.
  /// \throws std::logic_error if called twice.
  std::shared_ptr<VoxelHashMap> releaseMap() {
    return map_.releaseForMapping();
  }

private:
  enum class Verdict { Still, Motion, Gap, NoSamples };

  /// The streaks of the Lost hysteresis.
  struct FitStreaks {
    unsigned bad = 0;  ///< consecutive bad scans, while Tracking
    unsigned good = 0; ///< consecutive good scans, while Lost
  };

  Verdict checkSamples(std::span<const msensor::IMUData> imu);
  void clearWindow();
  /// clearWindow(), and the stillness check starts afresh too.
  void forgetSamples();
  void beginEpisode(std::vector<AlignmentHint> hints);
  void updatePrior();
  void restart(LocalizerDecision &decision, Verdict verdict);

  /// Confirms the pending acceptance, or takes it back.
  LocalizerDecision
  onFirstScanAfterAcceptance(std::span<const msensor::IMUData> imu);
  void discardAcceptance(Verdict verdict, LocalizerDecision &decision);

  /// The full window: aligned, then accepted or rejected.
  LocalizerDecision alignWindow(std::uint64_t end_ns);
  /// Aligns the window against each hint until one is accepted (returns its
  /// index) and leaves the last alignment in last_alignment_.
  std::optional<std::size_t> alignHints(bool &every_search_too_large);
  void acceptWindow(std::size_t hint_index, std::uint64_t end_ns,
                    LocalizerDecision &decision);
  void rejectWindow(bool every_search_too_large, LocalizerDecision &decision);

  /// The transitions out of Tracking and out of Lost, for one scan's fit.
  TrackTransition followTracking(bool bad, const RegistrationFit &fit,
                                 std::uint64_t end_ns);
  TrackTransition followLost(const RegistrationFit &fit, std::uint64_t end_ns);

  LocalizationMap map_;
  std::unique_ptr<IInitialAligner> aligner_;
  LocalizationParameters parameters_;
  std::vector<AlignmentHint> start_hints_;
  std::vector<AlignmentHint> hints_;
  double imu_scale_;
  std::shared_ptr<spdlog::logger> logger_;

  LocalizationState state_ = LocalizationState::Initializing;
  bool first_scan_pending_ = false; ///< Tracking, acceptance not yet confirmed
  bool last_scan_tracked_ = false;
  unsigned attempts_ = 0;

  // The window.
  PointCloud window_;
  std::vector<std::uint64_t> window_stamps_;
  std::vector<std::uint64_t>
      pending_stamps_; ///< the acceptance's, until confirmed
  Eigen::Vector3d force_sum_ = Eigen::Vector3d::Zero(); ///< scaled samples
  std::size_t force_count_ = 0;
  std::optional<std::uint64_t> last_sample_ns_;
  unsigned moving_run_ = 0; ///< contiguous moving samples at the end

  // Poses.
  Eigen::Affine3d prior_ = Eigen::Affine3d::Identity();
  Eigen::Affine3d estimate_ = Eigen::Affine3d::Identity();
  std::optional<Eigen::Affine3d> last_good_;
  std::optional<std::uint64_t> accepted_at_ns_;
  std::optional<InitialAlignment> last_alignment_;

  // Lost hysteresis.
  FitStreaks streaks_;
  std::uint64_t lost_since_ns_ = 0;
  std::size_t lost_run_scans_ = 0;

  LocalizerCounters counters_;
};

} // namespace mslam
