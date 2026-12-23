#pragma once

#include "mslam/common/Points.hh"
#include "mslam/map/IMap.hh"
#include "mslam/slam/SE3.hh"
#include "mslam/slam/registration/IcpWorkspace.hh"

#include <Eigen/Dense>
#include <chrono>
#include <optional>

// The round loop the ICP-style registrations share: find the constraints, let
// the registration solve them, move the source cloud, stop when the pose no
// longer moves.
namespace mslam {

/// Whether a registration round moved the pose from @p before to @p after by
/// less than 0.1 millimetre and 0.1 milliradian (se3Log of the relative pose):
/// rounds that no longer move it are what ends an ICP loop early.
///
/// The registrations used to count rounds whose optimizer returned SMALL_DELTA
/// instead. That status only says the round's own solve converged (its last
/// tiny step was rejected on a rounding-level cost increase), not that the
/// re-associated correspondences stopped moving the pose: point-to-point ICP
/// on planar scenes converges every round while still sliding millimetres per
/// round, and the old criterion stopped it after five rounds.
inline bool isNegligibleRoundStep(const Eigen::Affine3d &before,
                                  const Eigen::Affine3d &after) {
  constexpr double kMaxTranslation = 1e-4; // m
  constexpr double kMaxRotation = 1e-4;    // rad
  const Vector6d step = se3Log(Eigen::Affine3d(after * before.inverse()));
  return step.head<3>().norm() < kMaxTranslation &&
         step.tail<3>().norm() < kMaxRotation;
}

/// What a registration says about one Align() besides the state it returns.
struct RegistrationReport {
  FirstRoundIncrement first_round;
  RegistrationFit fit;
  /// How tightly the scan alone fixes the final pose; the default (infinite
  /// sigmas) when `fit` is invalid.
  ScanTrust trust;
};

/// The outcome of runIcpRounds().
struct IcpOutcome {
  Eigen::Affine3d pose; ///< where the last solved round left it
  RegistrationReport report;
  /// A round found no constraint, which ended the loop (the pose is the one
  /// before that round). `report.fit` is invalid then.
  bool unmatched = false;
};

/**
 * @brief Runs the registration rounds of @p scan against @p map from
 * @p initial_guess.
 *
 * Each round finds the point-to-plane constraints in @p icp (begin() is called
 * here) and calls `solve(pose_before)`, which returns the pose that minimizes
 * them, `pose_before` being the one the source cloud was moved by. Then
 * `after_round(round)` is called (counted from 0). The loop ends after
 * `registration_iterations` rounds, after more than three negligible steps
 * (not necessarily consecutive) or when a round finds no constraint. The fit
 * and the trust are those of the last round's constraints at the final pose.
 */
template <class SolveRound, class AfterRound>
IcpOutcome runIcpRounds(IcpWorkspace &icp, const IMap &map,
                        const PointCloud &scan,
                        const Eigen::Affine3d &initial_guess,
                        SolveRound &&solve, AfterRound &&after_round) {
  static constexpr int k_max_negligible_steps = 3;
  const auto &parameters = icp.parameters();

  IcpOutcome outcome;
  auto total_T = initial_guess;
  icp.begin(map, scan, total_T);

  // The pose the round that built the constraints in the workspace started
  // from (none if the last round found no constraints).
  std::optional<Eigen::Affine3d> constraints_pose;
  int negligible_steps = 0;
  for (int i = 0; i < parameters.registration_iterations; ++i) {
    constraints_pose.reset();
    if (icp.findPlaneConstraints(map) == 0) {
      outcome.unmatched = true;
      break;
    }

    const auto solve_start = std::chrono::steady_clock::now();
    // The source cloud is the scan moved by the pose of the start of the round.
    const Eigen::Affine3d pose_before = total_T;
    constraints_pose = pose_before;
    total_T = solve(pose_before);
    icp.timings().solve += std::chrono::steady_clock::now() - solve_start;

    if (i == 0) {
      const Vector6d step =
          se3Log(Eigen::Affine3d(total_T * pose_before.inverse()));
      outcome.report.first_round = {true, step.head<3>().norm(),
                                    step.tail<3>().norm()};
    }
    // Re-transformed from the original scan for the next search.
    icp.resetSource(total_T);
    after_round(i);

    if (isNegligibleRoundStep(pose_before, total_T)) {
      if (++negligible_steps > k_max_negligible_steps) {
        break;
      }
    }
  }

  if (constraints_pose.has_value()) {
    const Eigen::Affine3d delta = total_T * constraints_pose->inverse();
    outcome.report.fit = icp.fitAfter(delta);
    // Read only: the solve is over.
    const Eigen::Vector3d sensor = total_T.translation();
    outcome.report.trust = scanTrust(icp.informationAfter(delta, sensor));
  }
  outcome.pose = total_T;
  return outcome;
}

} // namespace mslam
