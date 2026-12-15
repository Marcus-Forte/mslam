#include "mslam/slam/registration/PointToPlaneRegistration.hh"
#include "moptim/AnalyticalCost.hh"
#include "moptim/LevenbergMarquardt.hh"
#include "mslam/slam/SE3.hh"
#include "mslam/slam/Transform.hh"
#include "mslam/slam/registration/PointDistance.hh"
#include <Eigen/Dense>
#include <cmath>
#include <optional>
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
  std::shared_ptr<PlaneCost> plane;
  moptim::LevenbergMarquardt<double> lm;
};

PointToPlaneRegistration::~PointToPlaneRegistration() = default;

PointToPlaneRegistration::PointToPlaneRegistration(
    int num_registration_iterations, int num_optimizer_iterations,
    float max_correspondence_distance, std::shared_ptr<spdlog::logger> logger,
    std::shared_ptr<ICorrespondenceFinder> correspondence_finder,
    std::shared_ptr<const ParallelExecutor> executor,
    std::shared_ptr<moptim::ExecutionContext> context)
    : icp_(IcpParameters{num_registration_iterations, num_optimizer_iterations,
                         max_correspondence_distance},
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
  static constexpr int k_maxSmallDeltaHits = 3;
  const auto &parameters = icp_.parameters();

  first_round_ = {};
  fit_ = {};
  confidence_ = {};
  auto total_T = toAffine(state);
  icp_.begin(map, scan, total_T);

  // The optimizer variable is the pose itself, stepped by the manifold.
  Eigen::Matrix<double, SE3Manifold::kAmbientDim, 1> pose;
  poseToStorage(total_T, pose.data());

  // The pose the round that built the constraints in the workspace started
  // from (none if the last round found no constraints).
  std::optional<Eigen::Affine3d> constraints_pose;
  int small_delta_hits = 0;
  for (int i = 0; i < parameters.registration_iterations; ++i) {
    constraints_pose.reset();
    if (icp_.findPlaneConstraints(map) == 0) {
      icp_.logger().warn(
          "3D registration found no correspondences; returning prior pose.");
      break;
    }

    const auto solve_start = std::chrono::steady_clock::now();
    // The source cloud is the scan moved by the pose of the start of the round.
    const Eigen::Affine3d pose_before = total_T;
    constraints_pose = pose_before;
    if (!solver_) {
      solver_ = std::make_unique<Solver>(manifold_, icp_, pose_before);
      if (loss_) {
        solver_->plane->setLossFunction(loss_);
      }
    } else {
      solver_->plane->setData(icp_.planeInputs().front().data(),
                              icp_.planeOffsets().data(),
                              icp_.planeOffsets().size());
      solver_->plane->setModel(Point3PlaneDistance(pose_before));
    }
    auto &lm = solver_->lm;
    lm.setMaxIterations(parameters.optimizer_iterations);
    icp_.attachObserver(lm);
    lm.optimize(pose.data());
    icp_.timings().solve += std::chrono::steady_clock::now() - solve_start;

    total_T = poseFromStorage(pose.data());
    if (i == 0) {
      const Eigen::Matrix<double, 6, 1> step =
          se3Log(Eigen::Affine3d(total_T * pose_before.inverse()));
      first_round_ = {true, step.head<3>().norm(), step.tail<3>().norm()};
    }
    icp_.resetSource(total_T);

    icp_.logger().debug("Registration Iteration: {}/{}", i + 1,
                        parameters.registration_iterations);

    if (isNegligibleRoundStep(pose_before, total_T)) {
      if (++small_delta_hits > k_maxSmallDeltaHits) {
        break;
      }
    }
  }

  if (constraints_pose.has_value()) {
    const Eigen::Affine3d delta = total_T * constraints_pose->inverse();
    fit_ = icp_.fitAfter(delta);
    // Read only: the solve is over. Not with a robust loss (see
    // lastConfidence()): confidence_ stays invalid.
    if (!loss_) {
      const auto confidence_start = std::chrono::steady_clock::now();
      const Eigen::Vector3d sensor = total_T.translation();
      confidence_ =
          lidarConfidence(icp_.informationAfter(delta, sensor), total_T);
      icp_.timings().confidence +=
          std::chrono::steady_clock::now() - confidence_start;
    }
  }
  return toSlamState(total_T);
}

} // namespace mslam
