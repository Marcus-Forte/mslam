#include "mslam/slam/registration/ImuRegistration.hh"

#include "moptim/AnalyticalCost.hh"
#include "moptim/FusedCost.hh"
#include "moptim/LevenbergMarquardt.hh"
#include "mslam/slam/SE3.hh"
#include "mslam/slam/Transform.hh"
#include "mslam/slam/registration/ImuPreintegrationFactor.hh"
#include "mslam/slam/registration/PointDistance.hh"

#include <Eigen/Dense>

namespace mslam {
namespace {

using Factor = ImuPreintegrationFactor;
using PlaneCost = moptim::AnalyticalCost<Point3PlaneDistance, double>;
// Analytical jacobian (ImuPreintegrationFactor::jacobian): one residual and
// jacobian evaluation per linear system instead of the 49 residuals of central
// differences over the 24 tangent dimensions.
using ImuCost = moptim::AnalyticalCost<ImuPreintegrationFactor, double>;
using Fused = moptim::FusedCost<double, PlaneCost, ImuCost>;

/// The optimizer variable, [pose_j | v_j | bg_j | ba_j | v_i | bg_i | ba_i].
using OptimizerState = Eigen::Matrix<double, Factor::kAmbientDim, 1>;
/// The constant input of the IMU factor, [pose_i | v | bg | ba].
using FactorInput = Eigen::Matrix<double, Factor::kInputDim, 1>;

// The new state starts at @p pose with the velocity and biases of
// @p prev_state, which is also where state_i's estimates of them start.
OptimizerState initialState(const Eigen::Affine3d &pose,
                            const SlamState &prev_state) {
  OptimizerState state;
  poseToStorage(pose, state.data());
  state.segment<3>(Factor::kExtrasJ) = prev_state.velocity;
  state.segment<3>(Factor::kExtrasJ + 3) = prev_state.gyro_bias;
  state.segment<3>(Factor::kExtrasJ + 6) = prev_state.accel_bias;
  state.segment<3>(Factor::kExtrasI) = prev_state.velocity;
  state.segment<3>(Factor::kExtrasI + 3) = prev_state.gyro_bias;
  state.segment<3>(Factor::kExtrasI + 6) = prev_state.accel_bias;
  return state;
}

// The previous state: its pose is fixed; its velocity/biases are the prior mean
// for state_i's estimated velocity/biases.
FactorInput factorInput(const SlamState &prev_state) {
  FactorInput input;
  poseToStorage(toAffine(prev_state), input.data());
  input.segment<3>(Factor::kPoseStorageDim) = prev_state.velocity;
  input.segment<3>(Factor::kPoseStorageDim + 3) = prev_state.gyro_bias;
  input.segment<3>(Factor::kPoseStorageDim + 6) = prev_state.accel_bias;
  return input;
}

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

  /// Points the point-to-plane cost at the constraints of the round that
  /// starts at @p pose_before.
  void setConstraints(const IcpWorkspace &icp,
                      const Eigen::Affine3d &pose_before) {
    plane->setData(icp.planeInputs().front().data(), icp.planeOffsets().data(),
                   icp.planeOffsets().size());
    plane->setModel(Point3PlaneDistance(pose_before));
  }

  /// Gives the IMU cost a scan's preintegration and previous state.
  void setImuFactor(const ImuPreintegrationFactor &factor,
                    const FactorInput &input) {
    imu->setModel(factor);
    // setData() keeps the cost pointing at the copy held here.
    previous_state = input;
    imu->setData(previous_state.data(), zeros.data(), 1);
  }

  /// The constant input of the IMU factor.
  FactorInput previous_state = FactorInput::Zero();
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
    std::shared_ptr<moptim::ExecutionContext> context,
    RegistrationMetric metric)
    : icp_(IcpParameters{num_registration_iterations, num_optimizer_iterations,
                         max_correspondence_distance, metric},
           std::move(logger), std::move(correspondence_finder),
           std::move(executor), std::move(context)),
      manifold_(Factor::makeManifold()) {}

SlamState ImuRegistration::Align(const SlamState &current, const IMap &map,
                                 const PointCloud &scan,
                                 const SlamState &prev_state,
                                 const ImuPreintegrator &preintegrator) {
  // Low weight so scan matching dominates pose. The preintegration covariance
  // models white noise only, which understates the real IMU error (sample
  // timing, lever arm, bias drift): with 0.01 living_room_garden ended 0.98 m
  // from its start, 0.003 to 0.0001 all pass (bench_slam, 2026-11-17).
  static constexpr double kImuWeight = 0.003;
  const auto &parameters = icp_.parameters();
  report_ = {};
  const auto initial = toAffine(current);

  // The optimizer variable is the state itself (see ImuPreintegrationFactor).
  // It lives across the registration rounds and is the result.
  OptimizerState state = initialState(initial, prev_state);
  // This scan's factor and its input; the solver keeps its own copies.
  const ImuPreintegrationFactor factor(preintegrator, kImuWeight);
  const FactorInput input = factorInput(prev_state);
  bool factor_is_set = false;

  // Scan-matching cost (point-to-plane, only the pose's 6 tangent dimensions)
  // of the round's constraints, and the IMU preintegration factor between the
  // fixed previous pose and the estimated state_j, with state_i's
  // velocity/biases estimated as well.
  const auto solve = [&](const Eigen::Affine3d &pose_before) {
    if (!solver_) {
      solver_ = std::make_unique<Solver>(manifold_, icp_, pose_before, factor);
    } else {
      solver_->setConstraints(icp_, pose_before);
    }
    if (!factor_is_set) {
      solver_->setImuFactor(factor, input);
      factor_is_set = true;
    }
    auto &lm = solver_->lm;
    lm.setMaxIterations(parameters.optimizer_iterations);
    icp_.attachObserver(lm);
    lm.optimize(state.data());
    return poseFromStorage(state.data());
  };

  const IcpOutcome outcome =
      runIcpRounds(icp_, map, scan, initial, solve, [](int /*round*/) {});
  if (outcome.unmatched) {
    icp_.logger().warn("ImuRegistration found no correspondences.");
  }
  report_ = outcome.report;

  SlamState result;
  setPose(result, outcome.pose);
  result.velocity = state.segment<3>(Factor::kExtrasJ);
  result.gyro_bias = state.segment<3>(Factor::kExtrasJ + 3);
  result.accel_bias = state.segment<3>(Factor::kExtrasJ + 6);

  return result;
}

} // namespace mslam
