#pragma once

#include "mslam/common/State.hh"
#include "mslam/slam/ImuPreintegration.hh"
#include "mslam/slam/registration/IcpRounds.hh"
#include "mslam/slam/registration/IcpWorkspace.hh"

#include "moptim/Manifold.hh"

#include <Eigen/Dense>
#include <memory>

namespace mslam {

/// Registration combining point-to-plane scan matching with an IMU
/// preintegration factor in a joint optimization of the new state (pose,
/// velocity, biases) and the previous state's velocity and biases. The scan
/// metric is selectable (point-to-plane by default, or point-to-point).
///
/// Unlike PointToPlaneRegistration it has no plain (state, map, scan)
/// alignment: it needs the previous state and the preintegrated IMU
/// measurements.
class ImuRegistration {
public:
  /// @param executor Runs the normal estimation (nullptr: sequential); give
  /// @p correspondence_finder the same one to parallelize the search too.
  /// @param context The moptim context of the costs (nullptr: a default one).
  /// @param metric What a correspondence constrains.
  ImuRegistration(int num_registration_iterations, int num_optimizer_iterations,
                  float max_correspondence_distance,
                  std::shared_ptr<spdlog::logger> logger,
                  std::shared_ptr<ICorrespondenceFinder> correspondence_finder,
                  std::shared_ptr<const ParallelExecutor> executor = nullptr,
                  std::shared_ptr<moptim::ExecutionContext> context = nullptr,
                  RegistrationMetric metric = RegistrationMetric::PointToPlane);

  /// Joint Align: optimizes pose, velocity, and biases of the new state, plus
  /// velocity and biases of the previous state (its pose stays fixed).
  /// @param state        Current state estimate (initial guess)
  /// @param map          Reference map for correspondences
  /// @param scan         Current scan in body frame
  /// @param prev_state   Previous optimized state (pose constant; velocity and
  ///                     biases are the prior mean for their re-estimation)
  /// @param preintegrator Accumulated IMU measurements since prev_state
  SlamState Align(const SlamState &state, const IMap &map,
                  const PointCloud &scan, const SlamState &prev_state,
                  const ImuPreintegrator &preintegrator);

  /// What the last Align() reported; the three accessors below are its parts.
  const RegistrationReport &lastReport() const { return report_; }

  const FirstRoundIncrement &lastFirstRound() const {
    return report_.first_round;
  }

  /// The fit of the last Align()'s final pose to its last round's constraints.
  const RegistrationFit &lastFit() const { return report_.fit; }

  /// How tightly the scan alone (no IMU term) fixes the last Align()'s final
  /// pose (ScanTrust). The default (infinite sigmas) when lastFit() is
  /// invalid.
  const ScanTrust &lastTrust() const { return report_.trust; }

  /// Time spent in the parts of every Align so far.
  const RegistrationTimings &timings() const { return icp_.timings(); }
  NormalCacheStatistics normalCacheStatistics() const {
    return icp_.normalCacheStatistics();
  }

  ImuRegistration(const ImuRegistration &) = delete;
  ImuRegistration &operator=(const ImuRegistration &) = delete;
  ~ImuRegistration();

private:
  /// The optimizer and its costs, kept from one round and scan to the next
  /// (ImuRegistration.cc).
  struct Solver;

  IcpWorkspace icp_;
  std::unique_ptr<Solver> solver_;
  /// SE3Manifold x Euclidean(18), shared with the optimizer and its costs.
  std::shared_ptr<const moptim::IManifold<double>> manifold_;
  RegistrationReport report_;
};

} // namespace mslam
