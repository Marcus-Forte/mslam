#include "mslam/slam/registration/PointToPlaneRegistration.hh"
#include "moptim/AnalyticalCost.hh"
#include "moptim/LevenbergMarquardt.hh"
#include "mslam/slam/SE3.hh"
#include "mslam/slam/Transform.hh"
#include "mslam/slam/registration/PointDistance.hh"
#include <Eigen/Dense>
#include <cmath>
#include <stdexcept>

namespace mslam {

namespace {
using PlaneCost = moptim::AnalyticalCost<Point3PlaneDistance, double>;
} // namespace

/// The point-to-plane cost and its optimizer, built on the first round and then
/// refreshed with each round's constraints and pose (setData/setModel): the
/// results of a cost built afresh every round, bit for bit, without rebuilding.
struct PointToPlaneRegistration::Solver {
  Solver(const std::shared_ptr<const SE3Manifold> &manifold,
         const IcpWorkspace &icp, const Eigen::Affine3d &pose_before)
      : plane(std::make_shared<PlaneCost>(
            icp.planeInputs().front().data(), icp.planeOffsets().data(),
            icp.planeOffsets().size(), 6, 1, manifold,
            Point3PlaneDistance(pose_before), /*active_param_dim=*/6,
            icp.context())),
        lm(manifold) {
    lm.addCost(plane);
  }

  /// Points the cost at the constraints of the round that starts at
  /// @p pose_before.
  void setConstraints(const IcpWorkspace &icp,
                      const Eigen::Affine3d &pose_before) {
    plane->setData(icp.planeInputs().front().data(), icp.planeOffsets().data(),
                   icp.planeOffsets().size());
    plane->setModel(Point3PlaneDistance(pose_before));
  }

  std::shared_ptr<PlaneCost> plane;
  moptim::LevenbergMarquardt<double> lm;
};

PointToPlaneRegistration::~PointToPlaneRegistration() = default;

PointToPlaneRegistration::PointToPlaneRegistration(
    int num_registration_iterations, int num_optimizer_iterations,
    float max_correspondence_distance, std::shared_ptr<spdlog::logger> logger,
    std::shared_ptr<ICorrespondenceFinder> correspondence_finder,
    std::shared_ptr<const ParallelExecutor> executor,
    std::shared_ptr<moptim::ExecutionContext> context,
    RegistrationMetric metric)
    : icp_(IcpParameters{num_registration_iterations, num_optimizer_iterations,
                         max_correspondence_distance, metric},
           std::move(logger), std::move(correspondence_finder),
           std::move(executor), std::move(context)) {}

void PointToPlaneRegistration::setRobustLoss(RobustLossKind kind,
                                             double scale_m) {
  switch (kind) {
  case RobustLossKind::None:
    loss_.reset();
    break;
  case RobustLossKind::Huber:
  case RobustLossKind::Cauchy:
    if (!std::isfinite(scale_m) || !(scale_m > 0.0)) {
      throw std::invalid_argument(
          "setRobustLoss: the scale must be finite and > 0");
    }
    if (kind == RobustLossKind::Huber) {
      loss_ = std::make_shared<moptim::HuberLoss<double>>(scale_m);
    } else {
      loss_ = std::make_shared<moptim::CauchyLoss<double>>(scale_m);
    }
    break;
  }
  if (solver_) {
    solver_->plane->setLossFunction(loss_);
  }
}

SlamState PointToPlaneRegistration::Align(const SlamState &state,
                                          const IMap &map,
                                          const PointCloud &scan) {
  const auto &parameters = icp_.parameters();
  report_ = {};
  const auto initial = toAffine(state);

  // The optimizer variable is the pose itself, stepped by the manifold.
  Eigen::Matrix<double, SE3Manifold::kAmbientDim, 1> pose;
  poseToStorage(initial, pose.data());

  const auto solve = [&](const Eigen::Affine3d &pose_before) {
    if (!solver_) {
      solver_ = std::make_unique<Solver>(manifold_, icp_, pose_before);
      if (loss_) {
        solver_->plane->setLossFunction(loss_);
      }
    } else {
      solver_->setConstraints(icp_, pose_before);
    }
    auto &lm = solver_->lm;
    lm.setMaxIterations(parameters.optimizer_iterations);
    icp_.attachObserver(lm);
    lm.optimize(pose.data());
    return poseFromStorage(pose.data());
  };
  const auto log_round = [&](int round) {
    icp_.logger().debug("Registration Iteration: {}/{}", round + 1,
                        parameters.registration_iterations);
  };

  const IcpOutcome outcome =
      runIcpRounds(icp_, map, scan, initial, solve, log_round);
  if (outcome.unmatched) {
    icp_.logger().warn(
        "3D registration found no correspondences; returning prior pose.");
  }
  report_ = outcome.report;
  return toSlamState(outcome.pose);
}

} // namespace mslam
