#pragma once

#include "mslam/common/Points.hh"
#include "mslam/common/State.hh"
#include "mslam/map/IMap.hh"
#include "mslam/slam/SE3Manifold.hh"
#include "mslam/slam/registration/IcpWorkspace.hh"

#include "moptim/LossFunction.hh"

#include <memory>

namespace mslam {

/// A robust loss on the point-to-plane residuals (metres). None is the plain
/// least squares every registration used before the option existed.
enum class RobustLossKind { None, Huber, Cauchy };

/// Point-to-plane ICP: minimizes the distance of each scan point to the plane
/// through its map correspondence (normal from a KNN neighbourhood), with an
/// analytical jacobian. The pose itself is the optimizer variable
/// (SE3Manifold).
class PointToPlaneRegistration {
public:
  /// @param executor Runs the normal estimation (nullptr: sequential); give
  /// @p correspondence_finder the same one to parallelize the search too.
  /// @param context The moptim context of the costs (nullptr: a default one).
  PointToPlaneRegistration(
      int num_registration_iterations, int num_optimizer_iterations,
      float max_correspondence_distance, std::shared_ptr<spdlog::logger> logger,
      std::shared_ptr<ICorrespondenceFinder> correspondence_finder,
      std::shared_ptr<const ParallelExecutor> executor = nullptr,
      std::shared_ptr<moptim::ExecutionContext> context = nullptr);

  /// Refines a pose estimate against the map.
  /// @param state Initial guess.
  /// @param map   Reference map.
  /// @param scan  Scan in the sensor (body) frame.
  /// @return The refined state.
  SlamState Align(const SlamState &state, const IMap &map,
                  const PointCloud &scan);

  /// Attaches a robust loss to the point-to-plane cost (Huber: quadratic up to
  /// @p scale_m, linear beyond; Cauchy: scale_m is its scale), for the Align
  /// calls that follow. RobustLossKind::None (the default) attaches nothing and
  /// the cost is the one of a registration without this option, bit for bit.
  /// \throws std::invalid_argument for a scale that is not finite and > 0.
  void setRobustLoss(RobustLossKind kind, double scale_m);

  /// The pose change the first round of the last Align() applied (invalid if
  /// that round found no correspondences).
  const FirstRoundIncrement &lastFirstRound() const { return first_round_; }

  /// The fit of the last Align()'s final pose to its last round's constraints.
  const RegistrationFit &lastFit() const { return fit_; }

  /// The confidence of the last Align()'s final pose (6 dimensions, the LiDAR
  /// group only), from the constraints lastFit() evaluates; invalid when it is.
  /// Not computed, so always invalid, while a robust loss is attached
  /// (setRobustLoss): the confidence needs the residuals weighted exactly as in
  /// the cost, and a loss's iteratively reweighted residuals are not what it
  /// models. (Only the localization aligner sets one, and it does not read the
  /// confidence.)
  const RegistrationConfidence &lastConfidence() const { return confidence_; }

  /// Time spent in the parts of every Align so far.
  const RegistrationTimings &timings() const { return icp_.timings(); }
  NormalCacheStatistics normalCacheStatistics() const {
    return icp_.normalCacheStatistics();
  }

  PointToPlaneRegistration(const PointToPlaneRegistration &) = delete;
  PointToPlaneRegistration &
  operator=(const PointToPlaneRegistration &) = delete;
  ~PointToPlaneRegistration();

private:
  /// The optimizer and its cost, kept from one round and Align to the next
  /// (PointToPlaneRegistration.cc).
  struct Solver;

  IcpWorkspace icp_;
  std::unique_ptr<Solver> solver_;
  /// Shared with the optimizer and its costs (they must use the same object).
  std::shared_ptr<const SE3Manifold> manifold_ =
      std::make_shared<SE3Manifold>();
  FirstRoundIncrement first_round_;
  RegistrationFit fit_;
  RegistrationConfidence confidence_;
  std::shared_ptr<moptim::LossFunction<double>> loss_; ///< null: none
};

} // namespace mslam
