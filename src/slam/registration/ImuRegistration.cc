#include "mslam/slam/registration/ImuRegistration.hh"

#include "moptim/AnalyticalCost.hh"
#include "moptim/FusedCost.hh"
#include "moptim/LevenbergMarquardt.hh"
#include "mslam/slam/SE3.hh"
#include "mslam/slam/Transform.hh"
#include "mslam/slam/registration/ImuPreintegrationFactor.hh"
#include "mslam/slam/registration/PointDistance.hh"

#include <Eigen/Dense>
#include <optional>

namespace mslam {
namespace {

using Factor = ImuPreintegrationFactor;
using PlaneCost = moptim::AnalyticalCost<Point3PlaneDistance, double>;
// Analytical jacobian (ImuPreintegrationFactor::jacobian): one residual and
// jacobian evaluation per linear system instead of the 49 residuals of central
// differences over the 24 tangent dimensions.
using ImuCost = moptim::AnalyticalCost<ImuPreintegrationFactor, double>;
using Fused = moptim::FusedCost<double, PlaneCost, ImuCost>;

} // namespace

/// The costs and LevenbergMarquardt over them fused into one cost (one dispatch
/// per evaluation), on the workspace's moptim context. Built on the first
/// round and then only refreshed: the point-to-plane cost gets each round's
/// constraints and pose (setData/setModel), the IMU factor each scan's
/// preintegration and previous state. Results are those of costs built afresh
/// every round, bit for bit.
struct ImuRegistration::Solver {
  Solver(std::shared_ptr<const moptim::IManifold<double>> manifold,
         const IcpWorkspace &icp, const Eigen::Affine3d &pose_before,
         ImuPreintegrationFactor factor)
      : plane(std::make_shared<PlaneCost>(
            icp.planeInputs().front().data(), icp.planeOffsets().data(),
            icp.planeOffsets().size(), 6, 1, manifold,
            Point3PlaneDistance(pose_before),
            /*active_param_dim=*/SE3Manifold::kTangentDim, icp.context())),
        imu(std::make_shared<ImuCost>(previous_state.data(), zeros.data(), 1,
                                      Factor::kInputDim, Factor::kResidualDim,
                                      manifold, std::move(factor), 0,
                                      icp.context())),
        lm(manifold) {
    lm.addCost(std::make_shared<Fused>(plane, imu));
  }

  /// The constant input of the IMU factor: the previous state as
  /// [pose_i(12) | v(3) | bg(3) | ba(3)].
  Eigen::Matrix<double, Factor::kInputDim, 1> previous_state =
      Eigen::Matrix<double, Factor::kInputDim, 1>::Zero();
  /// Observation placeholder (unused by ImuPreintegrationFactor).
  Eigen::Matrix<double, Factor::kResidualDim, 1> zeros =
      Eigen::Matrix<double, Factor::kResidualDim, 1>::Zero();
  std::shared_ptr<PlaneCost> plane;
  std::shared_ptr<ImuCost> imu;
  moptim::LevenbergMarquardt<double> lm;
};

ImuRegistration::~ImuRegistration() = default;

ImuRegistration::ImuRegistration(
    int num_registration_iterations, int num_optimizer_iterations,
    float max_correspondence_distance, std::shared_ptr<spdlog::logger> logger,
    std::shared_ptr<ICorrespondenceFinder> correspondence_finder,
    std::shared_ptr<const ParallelExecutor> executor,
    std::shared_ptr<moptim::ExecutionContext> context)
    : icp_(IcpParameters{num_registration_iterations, num_optimizer_iterations,
                         max_correspondence_distance},
           std::move(logger), std::move(correspondence_finder),
           std::move(executor), std::move(context)),
      manifold_(Factor::makeManifold()) {}

SlamState ImuRegistration::Align(const SlamState &current, const IMap &map,
                                 const PointCloud &scan,
                                 const SlamState &prev_state,
                                 const ImuPreintegrator &preintegrator) {
  static constexpr int k_maxSmallDeltaHits = 3;
  // Low weight so scan matching dominates pose. The preintegration covariance
  // models white noise only, which understates the real IMU error (sample
  // timing, lever arm, bias drift): with 0.01 living_room_garden ended 0.98 m
  // from its start, 0.003 to 0.0001 all pass (bench_slam, 2026-11-17).
  static constexpr double kImuWeight = 0.003;
  const auto &parameters = icp_.parameters();

  first_round_ = {};
  fit_ = {};
  confidence_ = {};
  auto total_T = toAffine(current);
  icp_.begin(map, scan, total_T);

  // The optimizer variable is the state itself (see ImuPreintegrationFactor):
  // [pose_j | v_j | bg_j | ba_j | v_i | bg_i | ba_i]. It lives across the
  // registration rounds and is the result.
  Eigen::Matrix<double, Factor::kAmbientDim, 1> state;
  poseToStorage(total_T, state.data());
  state.segment<3>(Factor::kExtrasJ) = prev_state.velocity;
  state.segment<3>(Factor::kExtrasJ + 3) = prev_state.gyro_bias;
  state.segment<3>(Factor::kExtrasJ + 6) = prev_state.accel_bias;
  state.segment<3>(Factor::kExtrasI) = prev_state.velocity;
  state.segment<3>(Factor::kExtrasI + 3) = prev_state.gyro_bias;
  state.segment<3>(Factor::kExtrasI + 6) = prev_state.accel_bias;

  // Previous state: its pose is fixed; its velocity/biases are the prior mean
  // for state_i's estimated velocity/biases.
  Eigen::Matrix<double, Factor::kInputDim, 1> prev_state_vec;
  poseToStorage(toAffine(prev_state), prev_state_vec.data());
  prev_state_vec.segment<3>(Factor::kPoseStorageDim) = prev_state.velocity;
  prev_state_vec.segment<3>(Factor::kPoseStorageDim + 3) = prev_state.gyro_bias;
  prev_state_vec.segment<3>(Factor::kPoseStorageDim + 6) =
      prev_state.accel_bias;
  bool factor_is_current = false;
  // One factor for the solver and the confidence, so both see the same
  // weights by construction (the solver keeps its own copy).
  const ImuPreintegrationFactor factor(preintegrator, kImuWeight);

  // The pose the round that built the constraints in the workspace started
  // from (none if the last round found no constraints).
  std::optional<Eigen::Affine3d> constraints_pose;
  int small_delta_hits = 0;

  for (int i = 0; i < parameters.registration_iterations; ++i) {
    constraints_pose.reset();
    if (icp_.findPlaneConstraints(map) == 0) {
      icp_.logger().warn("ImuRegistration found no correspondences.");
      break;
    }

    const auto solve_start = std::chrono::steady_clock::now();

    // Scan-matching cost (point-to-plane, only the pose's 6 tangent
    // dimensions): this round's constraints, whose source cloud is the scan
    // moved by the pose at the start of the round. IMU preintegration factor
    // between the fixed previous pose and the estimated state_j, with state_i's
    // velocity/biases estimated as well: this scan's preintegration.
    const Eigen::Affine3d pose_before = total_T;
    constraints_pose = pose_before;
    if (!solver_) {
      solver_ = std::make_unique<Solver>(manifold_, icp_, pose_before, factor);
    } else {
      solver_->plane->setData(icp_.planeInputs().front().data(),
                              icp_.planeOffsets().data(),
                              icp_.planeOffsets().size());
      solver_->plane->setModel(Point3PlaneDistance(pose_before));
      if (!factor_is_current) {
        solver_->imu->setModel(factor);
      }
    }
    if (!factor_is_current) {
      // setData() keeps the cost pointing at the copy in the solver.
      solver_->previous_state = prev_state_vec;
      solver_->imu->setData(solver_->previous_state.data(),
                            solver_->zeros.data(), 1);
      factor_is_current = true;
    }
    auto &lm = solver_->lm;
    lm.setMaxIterations(parameters.optimizer_iterations);
    icp_.attachObserver(lm);
    lm.optimize(state.data());
    icp_.timings().solve += std::chrono::steady_clock::now() - solve_start;

    total_T = poseFromStorage(state.data());
    if (i == 0) {
      const Eigen::Matrix<double, 6, 1> step =
          se3Log(Eigen::Affine3d(total_T * pose_before.inverse()));
      first_round_ = {true, step.head<3>().norm(), step.tail<3>().norm()};
    }

    // Update source cloud with new pose for next correspondence search,
    // re-transforming from the original scan.
    icp_.resetSource(total_T);

    if (isNegligibleRoundStep(pose_before, total_T)) {
      if (++small_delta_hits > k_maxSmallDeltaHits)
        break;
    }
  }

  if (constraints_pose.has_value()) {
    const Eigen::Affine3d delta = total_T * constraints_pose->inverse();
    fit_ = icp_.fitAfter(delta);
    // Read only, after the solve: the factor the solver was given (the
    // solver's copy stays untouched), linearized at the final state.
    const auto confidence_start = std::chrono::steady_clock::now();
    const Eigen::Vector3d sensor = total_T.translation();
    confidence_ = imuConfidence(
        icp_.informationAfter(delta, sensor),
        linearizeImuFactor(factor, state.data(), prev_state_vec.data()),
        total_T);
    icp_.timings().confidence +=
        std::chrono::steady_clock::now() - confidence_start;
  }

  SlamState result;
  setPose(result, total_T);
  result.velocity = state.segment<3>(Factor::kExtrasJ);
  result.gyro_bias = state.segment<3>(Factor::kExtrasJ + 3);
  result.accel_bias = state.segment<3>(Factor::kExtrasJ + 6);

  return result;
}

} // namespace mslam
