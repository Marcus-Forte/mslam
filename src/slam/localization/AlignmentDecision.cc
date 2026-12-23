#include "mslam/slam/localization/AlignmentDecision.hh"

#include <algorithm>

namespace mslam {

bool distinctPoses(const Eigen::Affine3d &a, const Eigen::Affine3d &b,
                   double distance, double angle) {
  if ((a.translation() - b.translation()).norm() > distance) {
    return true;
  }
  const Eigen::Matrix3d relative =
      a.linear().transpose() * b.linear(); // not auto: no dangling block
  return Eigen::AngleAxisd(relative).angle() > angle;
}

std::size_t bestAlignment(std::span<const AlignmentResult> results) {
  const bool any_plausible = std::any_of(
      results.begin(), results.end(),
      [](const AlignmentResult &result) { return result.plausible; });
  std::size_t best = 0;
  if (any_plausible) {
    bool found = false;
    for (std::size_t i = 0; i < results.size(); ++i) {
      if (results[i].plausible &&
          (!found ||
           results[i].fine.fit.rms_m < results[best].fine.fit.rms_m)) {
        best = i;
        found = true;
      }
    }
  } else {
    for (std::size_t i = 1; i < results.size(); ++i) {
      if (results[i].fine.fit.matched > results[best].fine.fit.matched) {
        best = i;
      }
    }
  }
  return best;
}

std::optional<std::size_t>
runnerUpAlignment(std::span<const AlignmentResult> results, std::size_t best,
                  double distance, double angle) {
  std::optional<std::size_t> runner;
  for (std::size_t i = 0; i < results.size(); ++i) {
    if (i == best || !results[i].plausible ||
        !distinctPoses(results[i].fine.pose, results[best].fine.pose, distance,
                       angle)) {
      continue;
    }
    if (!runner ||
        results[i].fine.fit.rms_m < results[*runner].fine.fit.rms_m) {
      runner = i;
    }
  }
  return runner;
}

double uniquenessRatio(double best_rms, double runner_rms) {
  if (best_rms > 0.0) {
    return runner_rms / best_rms;
  }
  return runner_rms > 0.0 ? std::numeric_limits<double>::infinity() : 1.0;
}

AlignmentDegeneracy alignmentDegeneracy(const Matrix6d &information,
                                        std::size_t matched) {
  AlignmentDegeneracy out;
  const double count = static_cast<double>(matched);
  const Eigen::SelfAdjointEigenSolver<Matrix6d> all(information);
  for (int i = 0; i < 6; ++i) {
    out.eigenvalues[static_cast<std::size_t>(i)] = all.eigenvalues()(i);
  }
  const Eigen::Matrix3d translation_block = information.topLeftCorner<3, 3>();
  const Eigen::Matrix3d rotation_block = information.bottomRightCorner<3, 3>();
  out.translation_information =
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(translation_block)
          .eigenvalues()(0) /
      count;
  out.rotation_information =
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(rotation_block)
          .eigenvalues()(0) /
      count;
  return out;
}

AlignmentReason judgeAlignment(const InitialAlignment &alignment,
                               const InitialAlignerParameters &parameters) {
  const auto &results = alignment.results;
  if (std::all_of(results.begin(), results.end(),
                  [](const AlignmentResult &result) {
                    return result.fine.fit.matched == 0;
                  })) {
    return AlignmentReason::NoConvergence;
  }
  if (std::none_of(
          results.begin(), results.end(),
          [](const AlignmentResult &result) { return result.plausible; })) {
    return alignment.fit.matched < parameters.min_matches
               ? AlignmentReason::TooFewMatches
               : AlignmentReason::LowMatchedFraction;
  }
  if (alignment.fit.rms_m > parameters.max_rms) {
    return AlignmentReason::HighRms;
  }
  if (alignment.runner_up &&
      alignment.runner_up->fit.rms_m <=
          parameters.uniqueness_ratio * alignment.fit.rms_m) {
    return AlignmentReason::Ambiguous;
  }
  if (alignment.translation_information <
          parameters.min_translation_information ||
      alignment.rotation_information < parameters.min_rotation_information) {
    return AlignmentReason::Degenerate;
  }
  return AlignmentReason::Accepted;
}

AlignmentReason decideAlignment(InitialAlignment &alignment,
                                const InitialAlignerParameters &parameters) {
  const std::size_t best = bestAlignment(alignment.results);
  const AlignmentResult &chosen = alignment.results[best];
  alignment.has_pose = true;
  alignment.pose = chosen.fine.pose;
  alignment.fit = chosen.fine.fit;

  // Degeneracy of the best, reported whatever the verdict.
  if (chosen.fine.fit.matched > 0) {
    const AlignmentDegeneracy degeneracy =
        alignmentDegeneracy(chosen.information, chosen.fine.fit.matched);
    alignment.has_information = true;
    alignment.eigenvalues = degeneracy.eigenvalues;
    alignment.translation_information = degeneracy.translation_information;
    alignment.rotation_information = degeneracy.rotation_information;
  }

  // The runner-up: a plausible result that is not the same place as the best.
  if (const auto runner = runnerUpAlignment(alignment.results, best,
                                            parameters.separation_distance,
                                            parameters.separation_angle)) {
    alignment.runner_up = alignment.results[*runner].fine;
    alignment.uniqueness =
        uniquenessRatio(chosen.fine.fit.rms_m, alignment.runner_up->fit.rms_m);
  }
  return judgeAlignment(alignment, parameters);
}

} // namespace mslam
