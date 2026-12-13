#pragma once

#include "mslam/common/Points.hh"
#include "mslam/config/IConfig.hh"
#include "mslam/map/IMap.hh"
#include "mslam/map/LocalizationMap.hh"
#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/Preprocessor.hh"
#include "mslam/slam/registration/IcpWorkspace.hh"
#include "mslam/slam/registration/PointToPlaneRegistration.hh"
#include "mslam/utils/Parallel.hh"

#include "moptim/ExecutionContext.hh"

#include <Eigen/Dense>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <optional>
#include <spdlog/logger.h>
#include <string_view>
#include <vector>

namespace mslam {

/// The search radius, in voxels, that makes a voxel map of @p resolution_m
/// answer a nearest-neighbour query out to @p gate_m: `ceil(gate / resolution)`
/// clamped to [1, VoxelHashMap::kMaxAdjacentVoxels]. A tolerance of 1e-6 keeps
/// a quotient such as 0.3 / 0.1 (3.0000000000000004) from costing an extra
/// ring of voxels. `ScanSequenceRegistration` has the same rule for its private
/// map.
struct SearchRadius {
  int voxels = 1;
  bool clamped = false; ///< The wanted radius was outside the range.
  double wanted = 1.0;  ///< Before clamping.
};
SearchRadius searchRadiusForGate(double gate_m, double resolution_m);

/// Every setting of the initial alignment (`localization.init_*`, todo.md
/// "Localization-only mode", Step 4b). The defaults are those of
/// LocalizationParameters.
struct InitialAlignerParameters {
  // The coarse map (built by LocalizationMap, see coarseMapParameters()).
  double coarse_resolution = 0.25;
  std::size_t coarse_max_points_per_voxel = 8;
  double coarse_gate = 1.0;
  // Window thinning (VoxelGrid centroids).
  double coarse_voxel = 0.1;
  double fine_gate = 0.3;
  double fine_voxel = 0.05;
  // ICP, per stage.
  int reg_iterations = 30;
  int optimizer_iterations = 5;
  // The candidates.
  double heading_step = 0.5236;
  double position_step = 1.0;
  std::size_t max_candidates = 100;
  std::size_t refine_candidates = 3;
  std::size_t max_refinements = 6;
  double separation_distance = 0.25;
  double separation_angle = 0.1745;
  // The decision.
  std::size_t min_matches = 1000;
  double min_matched_fraction = 0.8;
  double max_rms = 0.03;
  double uniqueness_ratio = 1.5;
  double min_translation_information = 0.03;
  double min_rotation_information = 0.1;
  // A robust loss on both ICP stages (Step 0b experiment; not a config key,
  // off by default: the stages are plain least squares, as before).
  RobustLossKind loss_kind = RobustLossKind::None;
  double loss_scale = 0.05; ///< m, used when loss_kind is not None

  /// The settings of the `localization` block.
  static InitialAlignerParameters
  fromLocalization(const LocalizationParameters &localization);
};

/// The coarse map's parameters for @p parameters: its voxel size and points
/// per voxel, and the search radius of searchRadiusForGate(coarse_gate,
/// coarse_resolution) (a warning on @p logger when it is clamped).
CoarseMapParameters
coarseMapParameters(const InitialAlignerParameters &parameters,
                    spdlog::logger &logger);

/// Why an alignment was or was not accepted, in the order the checks run.
enum class AlignmentReason {
  Accepted,
  TooFewPoints,   ///< the fine-thinned window has fewer than min_matches points
  NoGravity,      ///< the specific force gives no usable orientation
  SearchTooLarge, ///< more candidates than max_candidates
  NoConvergence,  ///< no refinement found a single correspondence
  TooFewMatches,  ///< no result has min_matches matches
  LowMatchedFraction, ///< no result has min_matched_fraction matched
  HighRms,            ///< the best result's RMS is above max_rms
  Ambiguous,          ///< a distinct runner-up fits almost as well
  Degenerate,         ///< the scene does not constrain the pose
};
std::string_view toString(AlignmentReason reason);

/// What the caller knows about where the sensor is: the hint of the config
/// (`localization.initial_pose`) and the window of the search around it.
struct AlignmentHint {
  InitialPose pose;            ///< x, y, z (m) and heading (rad), map frame
  double position_sigma = 0.0; ///< m, >= 0
  double heading_sigma = 0.0;  ///< rad, >= 0; pi or more is a full sweep
};

/// A pose and the fresh fit measured at it (measureFit()).
struct AlignedPose {
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  RegistrationFit fit;
};

/// One start of the search: where it put the sensor and how the coarse map
/// scored it.
struct AlignmentCandidate {
  double heading = 0.0;                             ///< rad
  Eigen::Vector2d offset = Eigen::Vector2d::Zero(); ///< m, from the hint's x, y
  std::size_t score = 0; ///< window points (coarse thinned) in occupied voxels
  bool refined = false;  ///< a coarse ICP started from it
};

/// A distinct result of the coarse stage, refined on the fine map.
struct AlignmentResult {
  std::size_t candidate = 0; ///< index of the candidate it started from
  Eigen::Affine3d coarse_pose = Eigen::Affine3d::Identity();
  AlignedPose fine;       ///< fine ICP pose and its fresh fit
  bool plausible = false; ///< matched and fraction pass the gates
};

/// Milliseconds (steady_clock) of the parts of one align().
struct AlignmentTimes {
  double thinning_ms = 0.0;
  double scoring_ms = 0.0;
  double coarse_ms = 0.0;
  double fine_ms = 0.0;
  double total_ms = 0.0;
};

/// The outcome of InitialAligner::align().
struct InitialAlignment {
  AlignmentReason reason = AlignmentReason::TooFewPoints;
  /// The best result's fine pose and fresh fit; set (has_pose) also on a
  /// rejection when there is a best, not for TooFewPoints, NoGravity and
  /// SearchTooLarge.
  bool has_pose = false;
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  RegistrationFit fit;

  /// The plausible result with the lowest RMS among those farther than the
  /// separation from the best (at the fine poses).
  std::optional<AlignedPose> runner_up;
  /// runner-up RMS / best RMS; +infinity without a runner-up.
  double uniqueness = std::numeric_limits<double>::infinity();

  /// Degeneracy of the best result, from the constraints of its fresh fit,
  /// with r = q - t (sensor-centred): H = sum [n; r x n][n; r x n]^T. The
  /// eigenvalues of H (ascending); the smallest eigenvalue of its translation
  /// block over the matched count (dimensionless, <= 1/3 for unit normals) and
  /// of its rotation block over the matched count (m^2). Set (has_information)
  /// whenever there is a best.
  bool has_information = false;
  std::array<double, 6> eigenvalues{};
  double translation_information = 0.0;
  double rotation_information = 0.0;

  std::size_t candidate_count = 0;
  std::size_t coarse_refinements = 0; ///< coarse ICPs run
  std::size_t distinct_results = 0;
  std::vector<AlignmentCandidate> candidates; ///< in candidate order
  std::vector<AlignmentResult> results; ///< distinct results, in order found
  std::size_t window_points = 0;
  std::size_t coarse_points = 0; ///< window points after the coarse thinning
  std::size_t fine_points = 0;   ///< and after the fine thinning
  AlignmentTimes times;

  bool accepted() const { return reason == AlignmentReason::Accepted; }
};

/// Whether @p hint is usable: every field finite, both sigmas >= 0. The rule of
/// InitialAligner::align(), shared with whoever holds a hint before it is
/// aligned (Localizer), so a bad hint is refused where it is given.
inline bool isValidHint(const AlignmentHint &hint) {
  return std::isfinite(hint.pose.x) && std::isfinite(hint.pose.y) &&
         std::isfinite(hint.pose.z) && std::isfinite(hint.pose.heading) &&
         std::isfinite(hint.position_sigma) && hint.position_sigma >= 0.0 &&
         std::isfinite(hint.heading_sigma) && hint.heading_sigma >= 0.0;
}

/**
 * @brief The seam between the localization state machine and the alignment: a
 * window of still scans, the gravity direction and a hint in, an
 * InitialAlignment out.
 *
 * Contract (InitialAligner is the implementation; tests use scripted fakes):
 * the call depends only on its arguments and the implementation's own
 * parameters, writes nothing outside them, and throws std::invalid_argument for
 * a hint that isValidHint() refuses. One object serves one caller at a time.
 */
class IInitialAligner {
public:
  virtual ~IInitialAligner() = default;

  /// See InitialAligner::align() for the arguments.
  virtual InitialAlignment align(const IMap &fine, const VoxelHashMap &coarse,
                                 const PointCloud &window,
                                 const Eigen::Vector3d &specific_force,
                                 const AlignmentHint &hint) = 0;
};

/**
 * @brief The global part of a localization start: from a hint, a window of
 * still scans and the gravity direction to a pose in the frozen map, or a
 * reason why not.
 *
 * It scores a grid of candidates (headings from the hint's heading sigma,
 * positions from its position sigma) on a coarse occupancy map, refines the
 * best few with point-to-plane ICP on a coarse map, refines the distinct
 * results on the fine map, and accepts the best only if it fits well, no
 * distinct result fits almost as well (uniqueness), and the scene constrains
 * all six degrees of freedom (degeneracy). See align() for the steps.
 *
 * Pure: the result depends only on the inputs and the parameters (the same
 * call gives the same bits, at any thread count), and nothing is read or
 * written outside the arguments. It owns its registrations, buffers and
 * executor, which live across calls, so one object serves one caller at a
 * time (not thread-safe). No I/O.
 *
 * The fine map is used as it is (its search radius is the caller's and is never
 * changed: a radius change would invalidate the normal cache and a radius of 8
 * costs 4913 voxel probes per empty query). The coarse map is the caller's
 * too; it carries its own radius (coarseMapParameters()).
 */
class InitialAligner : public IInitialAligner {
public:
  /// @param num_threads as `slam.num_threads` (1 sequential, 0 every hardware
  /// thread). The result does not depend on it.
  InitialAligner(const InitialAlignerParameters &parameters,
                 std::shared_ptr<spdlog::logger> logger, unsigned num_threads);

  /**
   * @param fine The frozen fine map (never written, its radius untouched).
   * @param coarse The coarse map of the same points.
   * @param window The points of the still scans, in the sensor frame (the
   *        init scans concatenated; the thinning is done here).
   * @param specific_force Mean accelerometer reading over the window, any
   *        scale: only its direction is used. It gives roll and pitch of every
   *        candidate (rotationFromHeadingAndGravity()).
   * @param hint Where the sensor is thought to be and how sure.
   * \throws std::invalid_argument for a non-finite hint or a negative sigma.
   */
  InitialAlignment align(const IMap &fine, const VoxelHashMap &coarse,
                         const PointCloud &window,
                         const Eigen::Vector3d &specific_force,
                         const AlignmentHint &hint) override;

  const InitialAlignerParameters &parameters() const { return parameters_; }

  InitialAligner(const InitialAligner &) = delete;
  InitialAligner &operator=(const InitialAligner &) = delete;

private:
  InitialAlignerParameters parameters_;
  std::shared_ptr<spdlog::logger> logger_;
  /// Declared before the registrations that use them; null when sequential.
  std::shared_ptr<const ParallelExecutor> executor_;
  std::shared_ptr<moptim::ExecutionContext> context_;
  PointToPlaneRegistration coarse_registration_;
  PointToPlaneRegistration fine_registration_;
  IcpWorkspace fit_; ///< measureFit() scratch, gate = fine_gate
  VoxelFilter filter_;
  PointCloud coarse_window_;
  PointCloud fine_window_;
};

/// The headings (rad) of a search around @p heading with sigma @p sigma and
/// step @p step, in candidate order (see InitialAligner): with
/// m = 0 if sigma <= step / 2 else ceil((sigma - step / 2) / step), the
/// headings heading + k step in the order k = 0, +1, -1, ..., +m, -m; when
/// (2m + 1) step >= 2 pi, instead n = ceil(2 pi / step - 1e-9) headings
/// heading + 2 pi k / n, k = 0 .. n - 1 (the full circle). std::nullopt when
/// there would be more than @p max_count (nothing is generated then). Exposed
/// for tests.
std::optional<std::vector<double>> alignmentHeadings(double heading,
                                                     double sigma, double step,
                                                     std::size_t max_count);

/// The position offsets (m) of a search with sigma @p sigma and step @p step:
/// (i step, j step) with hypot(i, j) step <= max(0, sigma - step / 2) + 1e-9,
/// ordered by radius, then by angle in [0, 2 pi) from +x (the centre first).
/// std::nullopt when there would be more than @p max_count. Exposed for tests.
std::optional<std::vector<Eigen::Vector2d>>
alignmentOffsets(double sigma, double step, std::size_t max_count);

} // namespace mslam
