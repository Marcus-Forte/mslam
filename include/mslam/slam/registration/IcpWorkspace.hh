#pragma once

#include "mslam/OptimizerObserver.hh"
#include "mslam/common/Points.hh"
#include "mslam/config/IConfig.hh"
#include "mslam/map/IMap.hh"
#include "mslam/slam/ICorrespondenceFinder.hh"
#include "mslam/slam/NormalEstimator.hh"
#include "mslam/slam/registration/RegistrationConfidence.hh"
#include "mslam/utils/Parallel.hh"

#include "moptim/ExecutionContext.hh"
#include "moptim/LevenbergMarquardt.hh"

#include <Eigen/Dense>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <spdlog/logger.h>
#include <vector>

namespace mslam {

/// Settings shared by the ICP-style registrations.
struct IcpParameters {
  int registration_iterations = 5; ///< Correspondence re-association rounds.
  int optimizer_iterations = 5;    ///< Optimizer iterations per round.
  float max_correspondence_distance = 0.1F;
};

/// Wall time spent in the parts of the registrations, summed over every Align
/// (bench_slam prints it). search: the 1-NN correspondence search; normals: the
/// normal estimation of the matched map points; assembly: building the
/// point-to-plane constraints; solve: building the costs and the optimizer
/// runs; confidence: the RegistrationConfidence after the last round (read
/// only, outside the solve). Reading the clock a few times per round costs
/// nothing measurable.
struct RegistrationTimings {
  std::chrono::nanoseconds search{0};
  std::chrono::nanoseconds normals{0};
  std::chrono::nanoseconds assembly{0};
  std::chrono::nanoseconds solve{0};
  std::chrono::nanoseconds confidence{0};

  RegistrationTimings &operator+=(const RegistrationTimings &other) {
    search += other.search;
    normals += other.normals;
    assembly += other.assembly;
    solve += other.solve;
    confidence += other.confidence;
    return *this;
  }
};

/// What the normal cache of an IcpWorkspace did over its begin() calls (summed
/// over workspaces by the registrations' owners). `entries` and `bytes` are the
/// state now (bytes is NormalEstimator::memoryBytes(): the capacity, so the
/// peak since the workspace was built, not the live entries).
struct NormalCacheStatistics {
  std::size_t begins = 0; ///< begin() calls
  std::size_t kept = 0;   ///< ... that kept the cache (same map and version)
  std::size_t resets = 0; ///< ... that dropped it: another map or version
  std::size_t over_cap =
      0;                   ///< ... that dropped it because it was above the cap
  std::size_t entries = 0; ///< map points cached now
  std::size_t bytes = 0;   ///< memory held by the cache (an estimate)

  NormalCacheStatistics &operator+=(const NormalCacheStatistics &other) {
    begins += other.begins;
    kept += other.kept;
    resets += other.resets;
    over_cap += other.over_cap;
    entries += other.entries;
    bytes += other.bytes;
    return *this;
  }
};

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
bool isNegligibleRoundStep(const Eigen::Affine3d &before,
                           const Eigen::Affine3d &after);

/// Size of the pose change the first registration round of an Align() applied:
/// the norms of the translation and rotation parts of
/// se3Log(T_after * T_before^-1). It measures how wrong the prior was. `valid`
/// is false if that round found no correspondences.
struct FirstRoundIncrement {
  bool valid = false;
  double translation_m = 0.0;
  double rotation_rad = 0.0;
};

/// How well the pose a registration ended on fits the point-to-plane
/// constraints of its last round: those constraints evaluated at the final pose
/// (not found again there, so it is cheap: one pass over them per Align). The
/// last round's pose before its solve is the one that built them, so this is
/// the fit the optimizer left, a little optimistic against a fresh search.
/// `valid` is false if no round found constraints, or if the last one found
/// none (the constraints of the round before are gone).
struct RegistrationFit {
  bool valid = false;
  std::size_t matched = 0; ///< point-to-plane constraints of the last round
  std::size_t points = 0;  ///< points of the scan
  double rms_m = 0.0;      ///< RMS of the constraints' residuals at the pose
  double matchedFraction() const {
    return points == 0
               ? 0.0
               : static_cast<double>(matched) / static_cast<double>(points);
  }
};

/**
 * @brief State and helpers shared by the registrations: configuration, the
 * moving source cloud, the correspondence search and the point-to-plane
 * constraint buffers.
 *
 * It is a concrete helper that a registration owns, not a base class, so each
 * registration exposes only the `Align` it actually supports. Buffers keep
 * their capacity between `Align` calls.
 *
 * The surface normals of the map points are cached across begin() calls while
 * the map's content is unchanged (same object, same IMap::contentVersion(),
 * which a map without a version never has): the frozen map of localization, the
 * candidates of one global alignment. In mapping the map changes with every
 * scan, so the cache is rebuilt each time as before. A normal depends only on
 * the map content, so keeping the cache changes no result bit. See
 * NormalEstimator.
 */
class IcpWorkspace {
public:
  /// Most normals a workspace keeps from one begin() to the next; above it
  /// begin() drops the cache. An entry is a map point, so the cache never
  /// holds more than the map (a map of 90k to 130k points filled 85k to 131k
  /// entries over a whole recording). It costs 32 bytes for the normal plus 20
  /// per hash bucket, and the table keeps 2 to 4 buckets per entry: 72 to 95
  /// bytes per entry (measured). The vector and the table grow in powers of
  /// two, so at 2^18 entries both are full at 19 MB, and a registration that
  /// crosses the cap (the check is only at begin(), never in the middle of
  /// one, so it changes no result) takes them to the next size, 38 MB. That is
  /// the peak of one workspace: tens of MB, a few of them per process (the
  /// two registrations of Slam, the aligner's fine and fit workspaces).
  /// Maps of 260k points or more, visited in full, drop the cache every 260k
  /// new entries and recompute them, as before the cache was kept.
  static constexpr std::size_t kMaxCachedNormals = std::size_t{1} << 18;

  /// @param executor Runs the normal estimation of new map points (nullptr:
  /// sequential). The correspondence search runs on whatever executor
  /// @p correspondence_finder was given.
  /// @param context The moptim context the registrations' costs run on
  /// (nullptr: a default-constructed one).
  IcpWorkspace(const IcpParameters &parameters,
               std::shared_ptr<spdlog::logger> logger,
               std::shared_ptr<ICorrespondenceFinder> correspondence_finder,
               std::shared_ptr<const ParallelExecutor> executor = nullptr,
               std::shared_ptr<moptim::ExecutionContext> context = nullptr);

  const IcpParameters &parameters() const { return parameters_; }
  spdlog::logger &logger() const { return *logger_; }

  /// Starts a registration of @p scan against @p map: the source cloud
  /// becomes @p scan transformed by @p initial_guess. @p scan must outlive the
  /// registration (it is read again by resetSource()). The normal cache is kept
  /// if @p map is the object and the content version of the previous begin()
  /// (and the cache is not above maxCachedNormals()), else dropped.
  void begin(const IMap &map, const PointCloud &scan,
             const Eigen::Affine3d &initial_guess);

  /// Moves the source cloud by @p delta (applied on the left).
  void moveSource(const Eigen::Affine3d &delta);

  /// Rebuilds the source cloud as the scan transformed by @p total.
  void resetSource(const Eigen::Affine3d &total);

  const PointCloud &source() const { return source_; }

  /// Finds the correspondences of the source cloud in the map. Their count
  /// is correspondences().size().
  void findCorrespondences(const IMap &map);
  const Correspondences &correspondences() const { return correspondences_; }

  /// findCorrespondences() plus a surface normal per matched map point, from
  /// which the point-to-plane constraints are assembled (points without a
  /// normal are dropped). Returns the number of constraints.
  ///
  /// Constraint i is the pair (planeInputs()[i], planeOffsets()[i]) =
  /// ([source_xyz, normal_xyz], normal . map_point), the layout of
  /// Point3PlaneDistance.
  std::size_t findPlaneConstraints(const IMap &map);

  std::span<const Eigen::Matrix<double, 6, 1>> planeInputs() const {
    return plane_inputs_;
  }
  std::span<const double> planeOffsets() const { return plane_offsets_; }

  /// The current constraints (of the last findPlaneConstraints()) evaluated
  /// after moving the source cloud by @p delta, applied on the left (the pose
  /// the round ended on times the inverse of the one it started from).
  RegistrationFit fitAfter(const Eigen::Affine3d &delta) const;

  /// The information of the same constraints moved by the same @p delta as
  /// fitAfter(), so it describes the fit fitAfter() reports: the J^T J of the
  /// point-to-plane residuals, their chi2 and count (PlaneInformation; rows
  /// [n, (q - @p centre) x n] with q the moved source point, accumulated
  /// sequentially in constraint order, so the result does not depend on the
  /// thread count). @p centre 0 gives the left increment [rho, omega]; the
  /// registrations pass the final sensor position (sensor-centred).
  PlaneInformation informationAfter(
      const Eigen::Affine3d &delta,
      const Eigen::Vector3d &centre = Eigen::Vector3d::Zero()) const;

  /// Forwards the optimizer telemetry to the logger, but only when debug
  /// logging is enabled: with no observer attached the optimizer neither reads
  /// the clock nor builds event payloads.
  void attachObserver(moptim::LevenbergMarquardt<double> &optimizer);

  /// The moptim context the registrations' costs run on.
  const std::shared_ptr<moptim::ExecutionContext> &context() const {
    return context_;
  }

  /// Replaces kMaxCachedNormals (tests, or a smaller budget).
  void setMaxCachedNormals(std::size_t entries) {
    max_cached_normals_ = entries;
  }
  std::size_t maxCachedNormals() const { return max_cached_normals_; }

  /// What the normal cache did so far, and its size now.
  NormalCacheStatistics normalCacheStatistics() const;

  /// Time spent so far (findPlaneConstraints() fills search, normals and
  /// assembly; the registrations add their solve time).
  RegistrationTimings &timings() { return timings_; }
  const RegistrationTimings &timings() const { return timings_; }

private:
  IcpParameters parameters_;
  std::shared_ptr<spdlog::logger> logger_;
  std::shared_ptr<ICorrespondenceFinder> correspondence_finder_;
  std::shared_ptr<const ParallelExecutor> executor_;
  std::shared_ptr<moptim::ExecutionContext> context_;
  NormalEstimator normal_estimator_;
  std::size_t max_cached_normals_ = kMaxCachedNormals;
  NormalCacheStatistics cache_statistics_;  ///< counters; sizes are read live
  std::vector<std::uint32_t> normal_slots_; ///< One per correspondence.
  std::optional<OptimizerObserver<double>> observer_;

  const PointCloud *scan_ = nullptr;
  PointCloud source_;
  Correspondences correspondences_;
  std::vector<Eigen::Matrix<double, 6, 1>> plane_inputs_;
  std::vector<double> plane_offsets_;
  RegistrationTimings timings_;
};

/// The fresh fit of @p pose: the fit that `ScanSequenceRegistration` reports
/// (`SequenceStep::matched_points`, `rms_m`) and `LoopCloser` gates on.
///
/// @p cloud is moved by @p pose, a new correspondence search runs against
/// @p map in @p workspace (distance gate and search of the workspace's
/// `IcpParameters`), and the RMS of the point-to-plane residuals of the
/// resulting constraints is taken at that pose, in constraint order. `points`
/// is @p cloud's size, `matched` the number of constraints; `valid` is true
/// when there is at least one (as in IcpWorkspace::fitAfter), and then
/// `rms_m` is the RMS; with none, `rms_m` is 0.
///
/// It is not `Slam::lastFit()` / IcpWorkspace::fitAfter, which re-evaluates the
/// constraints of the last registration round at the final pose (no new
/// search, a little optimistic, over the preprocessed scan) and whose
/// thresholds do not transfer: this one searches afresh, over whatever cloud
/// and map the caller passes (for `ScanSequenceRegistration`, the centroid
/// thinned cloud against its private map, whose search radius is
/// `ceil(gate / resolution)`). The localization aligner gates on this one.
///
/// @p workspace is used as scratch (begin() is called on it, which keeps its
/// normal cache only if @p map was its previous map at the same version) and
/// should be a second workspace, not the one an
/// alignment is running in. @p cloud must outlive the call.
RegistrationFit measureFit(IcpWorkspace &workspace, const IMap &map,
                           const PointCloud &cloud,
                           const Eigen::Affine3d &pose);

} // namespace mslam
