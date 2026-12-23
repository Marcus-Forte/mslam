#pragma once

#include "msensor/interface/IImu.hh"
#include "mslam/common/Points.hh"
#include "mslam/config/Configuration.hh"
#include "mslam/map/IMap.hh"
#include "mslam/slam/ImuPreintegration.hh"
#include "mslam/slam/registration/ImuRegistration.hh"
#include "mslam/slam/registration/PointToPlaneRegistration.hh"
#include "mslam/utils/Parallel.hh"

#include "moptim/ExecutionContext.hh"

#include <Eigen/Dense>
#include <cstdint>
#include <memory>
#include <optional>
#include <spdlog/logger.h>

namespace mslam {

/// Cheap counters over the registered scans (a few additions per scan).
struct RegistrationStats {
  std::size_t imu_scans = 0; ///< scans registered with the IMU factor
  /// Scans registered against the map only (IMU disabled, or no IMU data
  /// integrated since the previous scan).
  std::size_t lidar_only_scans = 0;
  /// Scans registered in ImuFusion::DeadReckoning mode: the dead-reckoned pose
  /// seeded a pose-only registration. Counted instead of imu_scans.
  std::size_t dead_reckoning_scans = 0;
  /// IMU-path (either fusion mode) scans whose first registration round found
  /// correspondences, and
  /// the sums of the pose increment that round applied (how far the
  /// IMU-predicted prior was from the registered pose).
  std::size_t first_round_scans = 0;
  double first_round_translation_sum_m = 0.0;
  double first_round_rotation_sum_rad = 0.0;
  /// Sum over the IMU-path scans (either fusion mode) of the time the
  /// preintegrator integrated.
  double preintegrated_seconds = 0.0;
  /// Over every registered scan (all three paths) whose registration left a
  /// valid RegistrationFit: how many, and the sums of the final point-to-plane
  /// RMS (m) and of the matched fraction (constraints / scan points).
  std::size_t fit_scans = 0;
  double fit_rms_sum_m = 0.0;
  double fit_matched_fraction_sum = 0.0;

  double meanFinalRmsMm() const {
    return fit_scans == 0
               ? 0.0
               : 1e3 * fit_rms_sum_m / static_cast<double>(fit_scans);
  }
  double meanMatchedFraction() const {
    return fit_scans == 0
               ? 0.0
               : fit_matched_fraction_sum / static_cast<double>(fit_scans);
  }

  double meanFirstRoundTranslationMm() const {
    return first_round_scans == 0 ? 0.0
                                  : 1e3 * first_round_translation_sum_m /
                                        static_cast<double>(first_round_scans);
  }
  double meanFirstRoundRotationMrad() const {
    return first_round_scans == 0 ? 0.0
                                  : 1e3 * first_round_rotation_sum_rad /
                                        static_cast<double>(first_round_scans);
  }
};

/// The LiDAR-inertial state estimator: IMU dead reckoning (Predict) and scan
/// to map registration (Update). It does no I/O; SlamPipeline drives it scan by
/// scan and SlamRunner feeds the pipeline from live sensors.
///
/// Not thread-safe: use it from the SLAM thread only.
class Slam {
public:
  Slam(const std::shared_ptr<spdlog::logger> &logger,
       const SlamConfiguration &config, const std::shared_ptr<IMap> &map);
  void ResetPose();
  /// Predicts the next pose from an IMU sample.
  void Predict(const msensor::IMUData &imuData);
  /// Corrects the pose estimate with a LiDAR scan.
  void Update(const Scan &lidarData);
  Pose3D getPose() const;
  Eigen::Affine3d getTransform() const;

  /// The registration map.
  const std::shared_ptr<IMap> &map() const { return map_; }

  const RegistrationStats &registrationStats() const { return stats_; }

  /// Time spent in the parts of both registrations (search, normals,
  /// constraint assembly, solve), summed over every Update().
  RegistrationTimings registrationTimings() const {
    RegistrationTimings total = registration_->timings();
    total += imu_registration_->timings();
    return total;
  }

  /// What the normal caches of both registrations did (kept across scans while
  /// the map's content version does not change, else rebuilt), summed.
  NormalCacheStatistics normalCacheStatistics() const {
    NormalCacheStatistics total = registration_->normalCacheStatistics();
    total += imu_registration_->normalCacheStatistics();
    return total;
  }

  /// The preintegrator of the scan in progress (what the next IMU-path
  /// Update() hands to the IMU factor).
  const ImuPreintegrator &preintegrator() const { return preintegrator_; }

  /// The current state (pose, velocity, biases), as of the last Predict or
  /// Update.
  const SlamState &state() const { return state_; }

  /// The pose change the first registration round of the last Update()
  /// applied: how far the prior was from the registered pose. Recorded for
  /// every registered scan, LiDAR-only ones included (the registrationStats()
  /// sums only cover the IMU-path scans). Invalid before the first Update and
  /// when that round found no correspondences.
  const FirstRoundIncrement &lastFirstRound() const {
    return last_report_.first_round;
  }

  /// The fit of the last Update()'s final pose to its last round's
  /// point-to-plane constraints (RMS and matched fraction), for every kind of
  /// registered scan. Invalid before the first Update and when no round found
  /// constraints.
  const RegistrationFit &lastFit() const { return last_report_.fit; }

  /// How tightly the scan of the last Update() fixes its pose (ScanTrust), on
  /// every registration path, from the constraints lastFit() evaluates. The
  /// default (infinite sigmas) before the first Update and whenever lastFit()
  /// is invalid. Computing it changes nothing in the estimate.
  const ScanTrust &lastTrust() const { return last_report_.trust; }

  /// Drops the IMU measurements accumulated since the last scan and the
  /// velocity estimate; the next prediction starts from the current pose.
  void ResetImuPreintegration();

  /**
   * @brief Puts the estimator at pose @p T (position and rotation) with zero
   *        velocity, as a localizer does once it knows where the sensor is.
   *
   * Keeps: the biases of the current state (zero at start; whatever the last
   * IMU-path scan estimated afterwards; a LiDAR-only scan leaves zeros, as
   * Update() documents), the registration map, the statistics and the last
   * fit. Resets: the preintegrator, restarted with those biases (not with
   * previous_state_'s, which ResetPose() leaves stale); previous_state_, set
   * to the reset state with has_previous_state_ on, so the first IMU factor
   * after the reset is anchored at T and not at the predicted end state of the
   * first scan (Update() anchors an unset previous state there); and the
   * gravity alignment, marked done, so the next IMU sample does not overwrite
   * the roll and pitch of @p T. The rotation is stored as mslam's Euler angles
   * (rotationToEuler()); keep the sensor's x axis away from vertical.
   *
   * Time: @p T holds at @p timestamp_ns, which is where the IMU clock is put.
   * The first Predict() afterwards integrates [timestamp_ns, its own stamp],
   * so with the timestamp of the last IMU sample (or split sample) consumed
   * before the call, the first scan's preintegration covers the interval from
   * the reset to that scan exactly once. Without it the clock is cleared, as
   * seeding and ResetImuPreintegration() do: the first sample only seeds the
   * clock and the interval up to it is skipped (at most one IMU period).
   * Either way the scan's registration does not integrate anything twice.
   *
   * Does not touch the registration map; the caller decides what map the next
   * Update() registers against.
   */
  void resetTo(const Eigen::Affine3d &T,
               std::optional<std::uint64_t> timestamp_ns = std::nullopt);

  /**
   * @brief Re-expresses the world-frame state in another frame, @p T_new_old
   *        being the pose of the old frame in the new one (p_new = T p_old):
   *        position T p, rotation R_T R, velocity R_T v, for both the state
   *        and the previous state of the last scan (what the IMU factor and
   *        dead reckoning's velocity difference are anchored on).
   *
   * Unchanged, because they are body-frame quantities or frame-independent:
   * the gyro and accelerometer biases, the preintegrator (its deltas are
   * relative to the body frame at the previous scan), the IMU clock, the
   * statistics, the first-round increment and the last fit (norms). The
   * registrations hold nothing in the world frame across Update() calls
   * (their source cloud, constraints, normals and optimizer inputs are rebuilt
   * from the state each Update()). The registration map is the caller's: if
   * the next Update() registers against a map in the new frame, hand it that
   * map; this method does not move it.
   *
   * Valid for z-up frames. The IMU factor and Predict() assume gravity along
   * -z of the world frame, so a tilt in @p T_new_old tilts gravity by as
   * much: a tilt above 1 degree is logged as a warning and applied anyway.
   * @p T_new_old must be rigid.
   */
  void changeFrame(const Eigen::Affine3d &T_new_old);

  /**
   * @brief Registers against another map from the next Update() on (the
   * mapping-to-localization switch hands it the frozen map).
   *
   * Nothing is dropped here: what depends on the old map is the surface normal
   * cache of each registration, keyed on the map object and its
   * contentVersion(), which the next Update() resets (IcpWorkspace::begin()).
   * The rest of the state is left alone: pose, velocity, biases,
   * preintegration, the IMU clock.
   * @p map must be in the frame the state is in (see changeFrame()).
   * \throws std::invalid_argument for a null map.
   */
  void setMap(std::shared_ptr<IMap> map);

private:
  bool TryInitializeGravityAlignment(const msensor::IMUData &imuData);
  /// Moves the IMU clock to @p timestamp_ns and returns the seconds since the
  /// previous sample: the interval to integrate. None for the sample that
  /// starts the clock, and for one that goes back or comes more than 1 s after
  /// the last, which also resets the preintegration.
  std::optional<double> advanceImuClock(std::uint64_t timestamp_ns);
  /// Integrates a sample of the gravity-aligned estimator over @p dt seconds:
  /// into the preintegrator, and forward into state_ (dead reckoning).
  void integrateImu(const msensor::IMUData &imuData, double dt);

  // The three ways Update() registers a scan. The first two need integrated IMU
  // time.
  void updateWithPreintegration(const Scan &lidarData);
  void updateWithDeadReckoning(const Scan &lidarData);
  void updateWithLidarOnly(const Scan &lidarData);
  /// Keeps what the registration of a scan reported and counts its fit.
  void record(const RegistrationReport &report);
  /// Adds the first round of an IMU-path scan to the statistics.
  void countFirstRound(const FirstRoundIncrement &first_round);

  // Members are listed in initialization order.
  std::shared_ptr<spdlog::logger> logger_;
  SlamConfiguration config_;
  /// Shared by both registrations and their correspondence finders; null when
  /// slam.num_threads is 1 (sequential).
  std::shared_ptr<const ParallelExecutor> executor_;
  /// The moptim context of both registrations' costs; slam.num_threads sets
  /// its threads too.
  std::shared_ptr<moptim::ExecutionContext> context_;
  std::unique_ptr<PointToPlaneRegistration> registration_;
  std::unique_ptr<ImuRegistration> imu_registration_;
  std::shared_ptr<IMap> map_;
  SlamState state_;
  std::optional<uint64_t> last_imu_timestamp_ns_;
  bool imu_gravity_aligned_ = false;

  // IMU preintegration state
  ImuPreintegrator preintegrator_{ImuNoiseParams{}};
  SlamState previous_state_;
  bool has_previous_state_ = false;
  RegistrationStats stats_;
  RegistrationReport last_report_; ///< of the last registered scan
};
} // namespace mslam
