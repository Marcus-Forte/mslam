#include "mslam/slam/localization/InitialAligner.hh"

#include "mslam/slam/CorrespondenceFinderLogger.hh"
#include "mslam/slam/ImuMath.hh"
#include "mslam/slam/Transform.hh"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numbers>
#include <numeric>
#include <stdexcept>
#include <string>

namespace mslam {

namespace {

using Clock = std::chrono::steady_clock;
using Matrix6d = Eigen::Matrix<double, 6, 6>;

double elapsedMs(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start)
      .count();
}

// What the coarse stage and the fine stage leave of one distinct result.
struct Refined {
  std::size_t candidate = 0;
  Eigen::Affine3d coarse_pose = Eigen::Affine3d::Identity();
  Eigen::Affine3d fine_pose = Eigen::Affine3d::Identity();
  RegistrationFit fit;
  Matrix6d information = Matrix6d::Zero(); // H of the fresh fit's constraints
  bool plausible = false;
};

// Whether two poses are distinct results: farther apart than the distance, or
// rotated against each other by more than the angle.
bool separated(const Eigen::Affine3d &a, const Eigen::Affine3d &b,
               double distance, double angle) {
  if ((a.translation() - b.translation()).norm() > distance) {
    return true;
  }
  const Eigen::Matrix3d relative =
      a.linear().transpose() * b.linear(); // not auto: no dangling block
  return Eigen::AngleAxisd(relative).angle() > angle;
}

// H = sum [n; r x n][n; r x n]^T over the constraints [q, n] of a fresh fit,
// with r = q - centre (sensor-centred, so the figures do not depend on where
// the map's origin is). In constraint order.
Matrix6d pointToPlaneInformation(
    std::span<const Eigen::Matrix<double, 6, 1>> constraints,
    const Eigen::Vector3d &centre) {
  Matrix6d information = Matrix6d::Zero();
  for (const auto &constraint : constraints) {
    const Eigen::Vector3d r = constraint.head<3>() - centre;
    const Eigen::Vector3d n = constraint.tail<3>();
    Eigen::Matrix<double, 6, 1> row;
    row.head<3>() = n;
    row.tail<3>() = r.cross(n);
    information += row * row.transpose();
  }
  return information;
}

void validateParameters(const InitialAlignerParameters &p) {
  const auto positive = [](const char *name, double value) {
    if (!std::isfinite(value) || !(value > 0.0)) {
      throw std::invalid_argument(std::string("InitialAligner: ") + name +
                                  " must be finite and > 0");
    }
  };
  positive("coarse_resolution", p.coarse_resolution);
  positive("coarse_gate", p.coarse_gate);
  positive("coarse_voxel", p.coarse_voxel);
  positive("fine_gate", p.fine_gate);
  positive("fine_voxel", p.fine_voxel);
  positive("heading_step", p.heading_step);
  positive("position_step", p.position_step);
  positive("separation_distance", p.separation_distance);
  positive("separation_angle", p.separation_angle);
  if (p.reg_iterations < 1 || p.optimizer_iterations < 1 ||
      p.max_candidates < 1 || p.refine_candidates < 1 ||
      p.max_refinements < 1 || p.coarse_max_points_per_voxel < 1) {
    throw std::invalid_argument(
        "InitialAligner: iteration and candidate counts must be >= 1");
  }
}

} // namespace

SearchRadius searchRadiusForGate(double gate_m, double resolution_m) {
  SearchRadius radius;
  radius.wanted = std::ceil(gate_m / resolution_m * (1.0 - 1e-6));
  const double clamped =
      std::clamp(radius.wanted, 1.0,
                 static_cast<double>(VoxelHashMap::kMaxAdjacentVoxels));
  radius.voxels = static_cast<int>(clamped);
  radius.clamped = clamped != radius.wanted;
  return radius;
}

InitialAlignerParameters InitialAlignerParameters::fromLocalization(
    const LocalizationParameters &localization) {
  InitialAlignerParameters p;
  p.coarse_resolution = localization.init_coarse_resolution;
  p.coarse_max_points_per_voxel = localization.init_coarse_max_points_per_voxel;
  p.coarse_gate = localization.init_coarse_gate;
  p.coarse_voxel = localization.init_coarse_voxel;
  p.fine_gate = localization.init_fine_gate;
  p.fine_voxel = localization.init_fine_voxel;
  p.reg_iterations = static_cast<int>(localization.init_reg_iterations);
  p.optimizer_iterations =
      static_cast<int>(localization.init_optimizer_iterations);
  p.heading_step = localization.init_heading_step;
  p.position_step = localization.init_position_step;
  p.max_candidates = localization.init_max_candidates;
  p.refine_candidates = localization.init_refine_candidates;
  p.max_refinements = localization.init_max_refinements;
  p.separation_distance = localization.init_separation_distance;
  p.separation_angle = localization.init_separation_angle;
  p.min_matches = localization.init_min_matches;
  p.min_matched_fraction = localization.init_min_matched_fraction;
  p.max_rms = localization.init_max_rms;
  p.uniqueness_ratio = localization.init_uniqueness_ratio;
  p.min_translation_information = localization.init_min_translation_information;
  p.min_rotation_information = localization.init_min_rotation_information;
  return p;
}

CoarseMapParameters
coarseMapParameters(const InitialAlignerParameters &parameters,
                    spdlog::logger &logger) {
  const SearchRadius radius =
      searchRadiusForGate(parameters.coarse_gate, parameters.coarse_resolution);
  if (radius.clamped) {
    logger.warn("init_coarse_gate {} m needs {} voxels of {} m; clamped to {}, "
                "so the effective coarse gate is about {} m",
                parameters.coarse_gate, radius.wanted,
                parameters.coarse_resolution, radius.voxels,
                radius.voxels * parameters.coarse_resolution);
  }
  CoarseMapParameters coarse;
  coarse.voxel_size = static_cast<float>(parameters.coarse_resolution);
  coarse.max_points_per_voxel = parameters.coarse_max_points_per_voxel;
  coarse.search_radius = radius.voxels;
  return coarse;
}

std::string_view toString(AlignmentReason reason) {
  switch (reason) {
  case AlignmentReason::Accepted:
    return "accepted";
  case AlignmentReason::TooFewPoints:
    return "too_few_points";
  case AlignmentReason::NoGravity:
    return "no_gravity";
  case AlignmentReason::SearchTooLarge:
    return "search_too_large";
  case AlignmentReason::NoConvergence:
    return "no_convergence";
  case AlignmentReason::TooFewMatches:
    return "too_few_matches";
  case AlignmentReason::LowMatchedFraction:
    return "low_matched_fraction";
  case AlignmentReason::HighRms:
    return "high_rms";
  case AlignmentReason::Ambiguous:
    return "ambiguous";
  case AlignmentReason::Degenerate:
    return "degenerate";
  }
  return "unknown";
}

std::optional<std::vector<double>> alignmentHeadings(double heading,
                                                     double sigma, double step,
                                                     std::size_t max_count) {
  if (!std::isfinite(heading) || !std::isfinite(sigma) || sigma < 0.0 ||
      !std::isfinite(step) || !(step > 0.0)) {
    throw std::invalid_argument(
        "alignmentHeadings: heading and sigma must be finite, sigma >= 0, "
        "step > 0");
  }
  constexpr double kTwoPi = 2.0 * std::numbers::pi;
  const double m =
      sigma <= step / 2.0 ? 0.0 : std::ceil((sigma - step / 2.0) / step);
  std::vector<double> headings;
  if ((2.0 * m + 1.0) * step >= kTwoPi) {
    const double count = std::ceil(kTwoPi / step - 1e-9);
    if (count > static_cast<double>(max_count)) {
      return std::nullopt;
    }
    const auto n = static_cast<std::size_t>(count);
    headings.reserve(n);
    for (std::size_t k = 0; k < n; ++k) {
      headings.push_back(heading + kTwoPi * static_cast<double>(k) /
                                       static_cast<double>(n));
    }
    return headings;
  }
  if (2.0 * m + 1.0 > static_cast<double>(max_count)) {
    return std::nullopt;
  }
  const auto rings = static_cast<long>(m);
  headings.push_back(heading);
  for (long k = 1; k <= rings; ++k) {
    headings.push_back(heading + static_cast<double>(k) * step);
    headings.push_back(heading - static_cast<double>(k) * step);
  }
  return headings;
}

std::optional<std::vector<Eigen::Vector2d>>
alignmentOffsets(double sigma, double step, std::size_t max_count) {
  if (!std::isfinite(sigma) || sigma < 0.0 || !std::isfinite(step) ||
      !(step > 0.0)) {
    throw std::invalid_argument(
        "alignmentOffsets: sigma must be finite and >= 0, step > 0");
  }
  const double radius = std::max(0.0, sigma - step / 2.0) + 1e-9;
  const double reach = radius / step; // in lattice units
  const double axis = std::floor(reach);
  if (2.0 * axis + 1.0 > static_cast<double>(max_count)) {
    return std::nullopt; // the axis alone holds too many
  }
  struct Entry {
    long i, j;
  };
  std::vector<Entry> entries;
  const auto limit = static_cast<long>(axis);
  for (long i = -limit; i <= limit; ++i) {
    // The row's extent from the circle, widened by one and then tested with the
    // same predicate for every cell, so the rounding of the square root cannot
    // change the set.
    const double rest = std::max(
        0.0, reach * reach - static_cast<double>(i) * static_cast<double>(i));
    const auto row = static_cast<long>(std::sqrt(rest)) + 1;
    for (long j = -row; j <= row; ++j) {
      if (std::hypot(static_cast<double>(i), static_cast<double>(j)) * step <=
          radius) {
        entries.push_back({i, j});
        if (entries.size() > max_count) {
          return std::nullopt;
        }
      }
    }
  }
  const auto angle = [](const Entry &e) {
    const double a =
        std::atan2(static_cast<double>(e.j), static_cast<double>(e.i));
    return a < 0.0 ? a + 2.0 * std::numbers::pi : a;
  };
  std::sort(entries.begin(), entries.end(),
            [&](const Entry &a, const Entry &b) {
              const long ra = a.i * a.i + a.j * a.j;
              const long rb = b.i * b.i + b.j * b.j;
              return ra != rb ? ra < rb : angle(a) < angle(b);
            });
  std::vector<Eigen::Vector2d> offsets;
  offsets.reserve(entries.size());
  for (const Entry &e : entries) {
    offsets.emplace_back(static_cast<double>(e.i) * step,
                         static_cast<double>(e.j) * step);
  }
  return offsets;
}

InitialAligner::InitialAligner(const InitialAlignerParameters &parameters,
                               std::shared_ptr<spdlog::logger> logger,
                               unsigned num_threads)
    : parameters_((validateParameters(parameters), parameters)),
      logger_(logger), executor_(makeParallelExecutor(num_threads, *logger)),
      context_(std::make_shared<moptim::ExecutionContext>()),
      coarse_registration_(parameters.reg_iterations,
                           parameters.optimizer_iterations,
                           static_cast<float>(parameters.coarse_gate), logger,
                           createLoggingCorrespondenceFinder(logger, executor_),
                           executor_, context_),
      fine_registration_(parameters.reg_iterations,
                         parameters.optimizer_iterations,
                         static_cast<float>(parameters.fine_gate), logger,
                         createLoggingCorrespondenceFinder(logger, executor_),
                         executor_, context_),
      fit_(IcpParameters{parameters.reg_iterations,
                         parameters.optimizer_iterations,
                         static_cast<float>(parameters.fine_gate)},
           logger, createLoggingCorrespondenceFinder(logger, executor_),
           executor_, context_) {
  context_->setThreads(num_threads);
  if (parameters.loss_kind != RobustLossKind::None) {
    coarse_registration_.setRobustLoss(parameters.loss_kind,
                                       parameters.loss_scale);
    fine_registration_.setRobustLoss(parameters.loss_kind,
                                     parameters.loss_scale);
  }
}

InitialAlignment InitialAligner::align(const IMap &fine,
                                       const VoxelHashMap &coarse,
                                       const PointCloud &window,
                                       const Eigen::Vector3d &specific_force,
                                       const AlignmentHint &hint) {
  const auto start = Clock::now();
  const InitialAlignerParameters &p = parameters_;

  if (!isValidHint(hint)) {
    throw std::invalid_argument(
        "InitialAligner::align: the hint must be finite with sigmas >= 0");
  }

  InitialAlignment out;
  out.window_points = window.size();
  const auto finish = [&](AlignmentReason reason) {
    out.reason = reason;
    out.times.total_ms = elapsedMs(start);
    return std::move(out);
  };

  // a. Thin the window for both stages.
  auto stage = Clock::now();
  filter_.apply(window, -1.0F, static_cast<float>(p.coarse_voxel),
                DownsampleFilter::VoxelGrid, 0.0F, coarse_window_);
  filter_.apply(window, -1.0F, static_cast<float>(p.fine_voxel),
                DownsampleFilter::VoxelGrid, 0.0F, fine_window_);
  out.coarse_points = coarse_window_.size();
  out.fine_points = fine_window_.size();
  out.times.thinning_ms = elapsedMs(stage);
  if (fine_window_.size() < p.min_matches) {
    return finish(AlignmentReason::TooFewPoints);
  }

  // b. The orientation every candidate shares (roll and pitch) is a function
  // of the heading and the gravity direction.
  if (!rotationFromHeadingAndGravity(hint.pose.heading, specific_force)) {
    return finish(AlignmentReason::NoGravity);
  }

  // c. The candidates: position index x heading count + heading index.
  const auto headings = alignmentHeadings(hint.pose.heading, hint.heading_sigma,
                                          p.heading_step, p.max_candidates);
  const auto offsets =
      alignmentOffsets(hint.position_sigma, p.position_step, p.max_candidates);
  if (!headings || !offsets ||
      headings->size() * offsets->size() > p.max_candidates) {
    if (headings && offsets) {
      out.candidate_count = headings->size() * offsets->size();
    }
    logger_->warn("initial alignment: the search is too large (more than {} "
                  "candidates); narrow the hint's sigmas or raise "
                  "init_max_candidates",
                  p.max_candidates);
    return finish(AlignmentReason::SearchTooLarge);
  }
  const std::size_t candidate_count = headings->size() * offsets->size();
  out.candidate_count = candidate_count;
  out.candidates.resize(candidate_count);
  std::vector<Eigen::Affine3d> starts(candidate_count);
  for (std::size_t position = 0; position < offsets->size(); ++position) {
    for (std::size_t h = 0; h < headings->size(); ++h) {
      const std::size_t index = position * headings->size() + h;
      const auto rotation =
          rotationFromHeadingAndGravity((*headings)[h], specific_force);
      if (!rotation) { // cannot happen once the check of b. passed
        return finish(AlignmentReason::NoGravity);
      }
      Eigen::Affine3d pose = Eigen::Affine3d::Identity();
      pose.linear() = *rotation;
      pose.translation() =
          Eigen::Vector3d(hint.pose.x + (*offsets)[position].x(),
                          hint.pose.y + (*offsets)[position].y(), hint.pose.z);
      starts[index] = pose;
      out.candidates[index].heading = (*headings)[h];
      out.candidates[index].offset = (*offsets)[position];
    }
  }

  // d. Score: the coarse-thinned window moved by each candidate, counted where
  // the coarse map's voxel is occupied. One slot per candidate, so the result
  // does not depend on the thread count.
  stage = Clock::now();
  std::vector<std::size_t> scores(candidate_count, 0);
  const auto score_range = [&](std::size_t begin, std::size_t end) {
    for (std::size_t c = begin; c < end; ++c) {
      const Eigen::Matrix3d r = starts[c].linear();
      const Eigen::Vector3d t = starts[c].translation();
      std::size_t count = 0;
      for (const Point &point : coarse_window_) {
        const double x = point.x;
        const double y = point.y;
        const double z = point.z;
        const Point moved(
            static_cast<float>(r(0, 0) * x + r(0, 1) * y + r(0, 2) * z + t.x()),
            static_cast<float>(r(1, 0) * x + r(1, 1) * y + r(1, 2) * z + t.y()),
            static_cast<float>(r(2, 0) * x + r(2, 1) * y + r(2, 2) * z + t.z()),
            point.intensity);
        count += coarse.isOccupied(moved) ? 1U : 0U;
      }
      scores[c] = count;
    }
  };
  if (executor_) {
    executor_->forRange(candidate_count, 1, score_range);
  } else {
    score_range(0, candidate_count);
  }
  for (std::size_t c = 0; c < candidate_count; ++c) {
    out.candidates[c].score = scores[c];
  }
  out.times.scoring_ms = elapsedMs(stage);

  // e. Coarse stage: the best scores first, ties to the lower index, until
  // enough distinct results exist or the budget of ICPs is spent.
  stage = Clock::now();
  std::vector<std::size_t> order(candidate_count);
  std::iota(order.begin(), order.end(), std::size_t{0});
  std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
    return scores[a] != scores[b] ? scores[a] > scores[b] : a < b;
  });
  std::vector<Refined> results;
  for (const std::size_t index : order) {
    if (results.size() >= p.refine_candidates ||
        out.coarse_refinements >= p.max_refinements) {
      break;
    }
    ++out.coarse_refinements;
    out.candidates[index].refined = true;
    const Eigen::Affine3d pose = toAffine(coarse_registration_.Align(
        toSlamState(starts[index]), coarse, coarse_window_));
    const bool duplicate = std::any_of(
        results.begin(), results.end(), [&](const Refined &earlier) {
          return !separated(earlier.coarse_pose, pose, p.separation_distance,
                            p.separation_angle);
        });
    if (!duplicate) {
      Refined refined;
      refined.candidate = index;
      refined.coarse_pose = pose;
      results.push_back(refined);
    }
  }
  out.times.coarse_ms = elapsedMs(stage);
  out.distinct_results = results.size();

  // f. Fine stage: ICP on the fine map from each coarse result, then a fresh
  // fit, and the information of its constraints.
  stage = Clock::now();
  for (Refined &result : results) {
    result.fine_pose = toAffine(fine_registration_.Align(
        toSlamState(result.coarse_pose), fine, fine_window_));
    result.fit = measureFit(fit_, fine, fine_window_, result.fine_pose);
    result.information = pointToPlaneInformation(
        fit_.planeInputs(), result.fine_pose.translation());
    result.plausible = result.fit.matched >= p.min_matches &&
                       result.fit.matchedFraction() >= p.min_matched_fraction;
  }
  out.times.fine_ms = elapsedMs(stage);

  out.results.reserve(results.size());
  for (const Refined &result : results) {
    AlignmentResult entry;
    entry.candidate = result.candidate;
    entry.coarse_pose = result.coarse_pose;
    entry.fine = {result.fine_pose, result.fit};
    entry.plausible = result.plausible;
    out.results.push_back(entry);
  }

  // g. Decision.
  const bool any_plausible =
      std::any_of(results.begin(), results.end(),
                  [](const Refined &result) { return result.plausible; });
  std::size_t best = 0;
  if (any_plausible) {
    bool found = false;
    for (std::size_t i = 0; i < results.size(); ++i) {
      if (results[i].plausible &&
          (!found || results[i].fit.rms_m < results[best].fit.rms_m)) {
        best = i;
        found = true;
      }
    }
  } else {
    for (std::size_t i = 1; i < results.size(); ++i) {
      if (results[i].fit.matched > results[best].fit.matched) {
        best = i;
      }
    }
  }
  const Refined &chosen = results[best];
  out.has_pose = true;
  out.pose = chosen.fine_pose;
  out.fit = chosen.fit;

  // Degeneracy of the best, reported whatever the verdict.
  if (chosen.fit.matched > 0) {
    out.has_information = true;
    const double matched = static_cast<double>(chosen.fit.matched);
    const Eigen::SelfAdjointEigenSolver<Matrix6d> all(chosen.information);
    for (int i = 0; i < 6; ++i) {
      out.eigenvalues[static_cast<std::size_t>(i)] = all.eigenvalues()(i);
    }
    const Eigen::Matrix3d translation_block =
        chosen.information.topLeftCorner<3, 3>();
    const Eigen::Matrix3d rotation_block =
        chosen.information.bottomRightCorner<3, 3>();
    out.translation_information =
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(translation_block)
            .eigenvalues()(0) /
        matched;
    out.rotation_information =
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(rotation_block)
            .eigenvalues()(0) /
        matched;
  }

  // The runner-up: a plausible result that is not the same place as the best.
  if (any_plausible) {
    std::optional<std::size_t> runner;
    for (std::size_t i = 0; i < results.size(); ++i) {
      if (i == best || !results[i].plausible ||
          !separated(results[i].fine_pose, chosen.fine_pose,
                     p.separation_distance, p.separation_angle)) {
        continue;
      }
      if (!runner || results[i].fit.rms_m < results[*runner].fit.rms_m) {
        runner = i;
      }
    }
    if (runner) {
      out.runner_up =
          AlignedPose{results[*runner].fine_pose, results[*runner].fit};
      const double best_rms = chosen.fit.rms_m;
      const double runner_rms = results[*runner].fit.rms_m;
      out.uniqueness = best_rms > 0.0
                           ? runner_rms / best_rms
                           : (runner_rms > 0.0 ? out.uniqueness : 1.0);
    }
  }

  if (std::all_of(results.begin(), results.end(), [](const Refined &result) {
        return result.fit.matched == 0;
      })) {
    return finish(AlignmentReason::NoConvergence);
  }
  if (!any_plausible) {
    return finish(chosen.fit.matched < p.min_matches
                      ? AlignmentReason::TooFewMatches
                      : AlignmentReason::LowMatchedFraction);
  }
  if (chosen.fit.rms_m > p.max_rms) {
    return finish(AlignmentReason::HighRms);
  }
  if (out.runner_up &&
      out.runner_up->fit.rms_m <= p.uniqueness_ratio * chosen.fit.rms_m) {
    return finish(AlignmentReason::Ambiguous);
  }
  if (out.translation_information < p.min_translation_information ||
      out.rotation_information < p.min_rotation_information) {
    return finish(AlignmentReason::Degenerate);
  }
  return finish(AlignmentReason::Accepted);
}

} // namespace mslam
