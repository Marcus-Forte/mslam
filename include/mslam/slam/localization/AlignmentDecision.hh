#pragma once

#include "mslam/slam/localization/InitialAligner.hh"

#include <Eigen/Dense>
#include <array>
#include <cstddef>
#include <optional>
#include <span>

namespace mslam {

// The decision of an initial alignment (InitialAligner's last step), from the
// refined results alone: pure functions, no map and no registration.

/// Whether two poses are distinct results: farther apart than @p distance (m),
/// or rotated against each other by more than @p angle (rad).
bool distinctPoses(const Eigen::Affine3d &a, const Eigen::Affine3d &b,
                   double distance, double angle);

/// The best of @p results (not empty): the plausible one with the lowest RMS;
/// without a plausible one, the one with the most matches. Ties go to the
/// earlier result.
std::size_t bestAlignment(std::span<const AlignmentResult> results);

/// The plausible result with the lowest RMS among those whose fine pose is
/// distinct from that of @p best, if there is one.
std::optional<std::size_t>
runnerUpAlignment(std::span<const AlignmentResult> results, std::size_t best,
                  double distance, double angle);

/// runner-up RMS / best RMS; with a best RMS of 0, +infinity for a runner-up
/// that is worse and 1 for one that is as good.
double uniquenessRatio(double best_rms, double runner_rms);

/// The degeneracy measures of InitialAlignment (see its members).
struct AlignmentDegeneracy {
  std::array<double, 6> eigenvalues{};
  double translation_information = 0.0;
  double rotation_information = 0.0;
};

/// @param information H of the fit's constraints.
/// @param matched The fit's matched count, above 0.
AlignmentDegeneracy alignmentDegeneracy(const Matrix6d &information,
                                        std::size_t matched);

/// The verdict on an alignment whose results, fit, runner-up and information
/// figures are filled in. The order of the checks is part of the contract:
/// NoConvergence, TooFewMatches or LowMatchedFraction (no plausible result),
/// HighRms, Ambiguous, Degenerate, else Accepted.
AlignmentReason judgeAlignment(const InitialAlignment &alignment,
                               const InitialAlignerParameters &parameters);

/// Chooses the best of alignment.results (not empty), fills has_pose, pose,
/// fit, the degeneracy measures, runner_up and uniqueness, and returns
/// judgeAlignment(). The reason member is left to the caller.
AlignmentReason decideAlignment(InitialAlignment &alignment,
                                const InitialAlignerParameters &parameters);

} // namespace mslam
