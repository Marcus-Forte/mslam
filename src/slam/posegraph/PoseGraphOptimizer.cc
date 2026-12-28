#include "mslam/slam/posegraph/PoseGraphOptimizer.hh"

#include "mslam/slam/SE3.hh"

#include <Eigen/Sparse> // IWYU pragma: keep
#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

namespace mslam {

namespace {

constexpr int kBlock = 6;

double huberCost(double mahalanobis, bool robust, double threshold) {
  if (!robust || mahalanobis <= threshold) {
    return 0.5 * mahalanobis * mahalanobis;
  }
  return threshold * (mahalanobis - 0.5 * threshold);
}

// IRLS weight rho'(e) / e.
double huberWeight(double mahalanobis, bool robust, double threshold) {
  if (!robust || mahalanobis <= threshold) {
    return 1.0;
  }
  return threshold / mahalanobis;
}

Vector6d edgeResidual(const PoseGraph &graph, const PoseEdge &edge) {
  const Eigen::Affine3d error = inverseRigid(edge.measured) *
                                (inverseRigid(graph.keyframes[edge.from].pose) *
                                 graph.keyframes[edge.to].pose);
  return se3Log(error);
}

double graphCost(const PoseGraph &graph, double threshold) {
  double cost = 0.0;
  for (const auto &edge : graph.edges) {
    const Vector6d r = edgeResidual(graph, edge);
    cost += huberCost(std::sqrt(std::max(0.0, r.dot(edge.information * r))),
                      edge.robust, threshold);
  }
  return cost;
}

// Taylor series below this angle: the closed forms cancel catastrophically.
constexpr double kSmallAngle = 1e-2;

Eigen::Matrix3d leftJacobianInverseSO3(const Eigen::Vector3d &omega) {
  const double phi = omega.norm();
  const Eigen::Matrix3d K = hat<double>(omega);
  const double c = phi < kSmallAngle
                       ? 1.0 / 12.0 + phi * phi / 720.0
                       : 1.0 / (phi * phi) - (1.0 + std::cos(phi)) /
                                                 (2.0 * phi * std::sin(phi));
  return Eigen::Matrix3d::Identity() - 0.5 * K + c * K * K;
}

// Barfoot, "State Estimation for Robotics", eq. 7.86.
Eigen::Matrix3d couplingQ(const Eigen::Vector3d &rho,
                          const Eigen::Vector3d &omega) {
  const double phi = omega.norm();
  const Eigen::Matrix3d W = hat<double>(omega);
  const Eigen::Matrix3d P = hat<double>(rho);
  double c1;
  double c2;
  double c3;
  if (phi < kSmallAngle) {
    const double p2 = phi * phi;
    c1 = 1.0 / 6.0 - p2 / 120.0;
    c2 = 1.0 / 24.0 - p2 / 720.0;
    c3 = 1.0 / 120.0 - p2 / 2520.0;
  } else {
    const double p3 = phi * phi * phi;
    c1 = (phi - std::sin(phi)) / p3;
    c2 = (phi * phi + 2.0 * std::cos(phi) - 2.0) / (2.0 * p3 * phi);
    c3 = (2.0 * phi - 3.0 * std::sin(phi) + phi * std::cos(phi)) /
         (2.0 * p3 * phi * phi);
  }
  const Eigen::Matrix3d WPW = W * P * W;
  return 0.5 * P + c1 * (W * P + P * W + WPW) +
         c2 * (W * W * P + P * W * W - 3.0 * WPW) + c3 * (WPW * W + W * WPW);
}

using Triplets = std::vector<Eigen::Triplet<double>>;

void addBlock(Triplets &triplets, std::size_t row, std::size_t col,
              const Matrix6d &block) {
  for (int r = 0; r < kBlock; ++r) {
    for (int c = 0; c < kBlock; ++c) {
      triplets.emplace_back(static_cast<int>(row) * kBlock + r,
                            static_cast<int>(col) * kBlock + c, block(r, c));
    }
  }
}

/// The Levenberg-Marquardt state of one optimization: the normal equations of
/// the variable keyframes (all but the first), the damping and the cost. The
/// poses are those of the graph, updated in place.
class LevenbergMarquardt {
public:
  /// @p graph has at least two keyframes and one edge; @p cost is its cost.
  LevenbergMarquardt(PoseGraph &graph, double huber_threshold,
                     double initial_lambda, double cost)
      : graph_(graph), huber_threshold_(huber_threshold),
        dim_(static_cast<Eigen::Index>((graph.keyframes.size() - 1) * kBlock)),
        lambda_(initial_lambda), cost_(cost), H_(dim_, dim_), b_(dim_),
        backup_(graph.keyframes.size()) {}

  /// Builds H and b at the current poses.
  void linearize() {
    triplets_.clear();
    b_.setZero();
    for (const auto &edge : graph_.edges) {
      addEdge(edge);
    }
    H_.setFromTriplets(triplets_.begin(), triplets_.end());
    diagonal_ = H_.diagonal();
  }

  /// One solve at the current damping. A step that lowers the cost is applied
  /// and the damping lowered; otherwise the poses stay and the damping rises.
  /// @return The largest component of the applied step, 0 when the cost no
  ///         longer drops measurably; nothing when no step was applied.
  std::optional<double> tryDampedStep() {
    Eigen::SparseMatrix<double> damped = H_;
    for (Eigen::Index k = 0; k < dim_; ++k) {
      damped.coeffRef(k, k) += lambda_ * std::max(diagonal_(k), 1e-9);
    }
    solver_.compute(damped);
    if (solver_.info() != Eigen::Success) {
      lambda_ *= 10.0;
      return std::nullopt;
    }
    const Eigen::VectorXd delta = solver_.solve(-b_);
    if (solver_.info() != Eigen::Success || !delta.allFinite()) {
      lambda_ *= 10.0;
      return std::nullopt;
    }

    applyStep(delta);
    const double new_cost = graphCost(graph_, huber_threshold_);
    if (!(new_cost < cost_)) {
      restorePoses();
      lambda_ *= 10.0;
      return std::nullopt;
    }
    double step_norm = delta.lpNorm<Eigen::Infinity>();
    const double decrease = cost_ - new_cost;
    cost_ = new_cost;
    lambda_ = std::max(lambda_ / 10.0, 1e-12);
    if (decrease <= 1e-14 * std::max(1.0, cost_)) {
      step_norm = 0.0; // no measurable progress left
    }
    return step_norm;
  }

  double cost() const { return cost_; }

private:
  void addEdge(const PoseEdge &edge) {
    const auto lin =
        linearizeEdge(graph_.keyframes[edge.from].pose,
                      graph_.keyframes[edge.to].pose, edge.measured);
    const double e = std::sqrt(
        std::max(0.0, lin.residual.dot(edge.information * lin.residual)));
    const Matrix6d W =
        huberWeight(e, edge.robust, huber_threshold_) * edge.information;
    // Keyframe 0 has no variables.
    if (edge.from > 0) {
      const std::size_t i = edge.from - 1;
      addBlock(triplets_, i, i,
               lin.jacobian_from.transpose() * W * lin.jacobian_from);
      b_.segment<kBlock>(static_cast<Eigen::Index>(i) * kBlock) +=
          lin.jacobian_from.transpose() * W * lin.residual;
    }
    if (edge.to > 0) {
      const std::size_t j = edge.to - 1;
      addBlock(triplets_, j, j,
               lin.jacobian_to.transpose() * W * lin.jacobian_to);
      b_.segment<kBlock>(static_cast<Eigen::Index>(j) * kBlock) +=
          lin.jacobian_to.transpose() * W * lin.residual;
    }
    if (edge.from > 0 && edge.to > 0) {
      const std::size_t i = edge.from - 1;
      const std::size_t j = edge.to - 1;
      const Matrix6d Hij = lin.jacobian_from.transpose() * W * lin.jacobian_to;
      addBlock(triplets_, i, j, Hij);
      addBlock(triplets_, j, i, Hij.transpose());
    }
  }

  /// Left increments on every variable pose, keeping the old ones.
  void applyStep(const Eigen::VectorXd &delta) {
    for (std::size_t k = 1; k < graph_.keyframes.size(); ++k) {
      backup_[k] = graph_.keyframes[k].pose;
      const Vector6d d =
          delta.segment<kBlock>(static_cast<Eigen::Index>(k - 1) * kBlock);
      graph_.keyframes[k].pose = se3Exp(d) * graph_.keyframes[k].pose;
    }
  }

  void restorePoses() {
    for (std::size_t k = 1; k < graph_.keyframes.size(); ++k) {
      graph_.keyframes[k].pose = backup_[k];
    }
  }

  PoseGraph &graph_;
  double huber_threshold_;
  Eigen::Index dim_;
  double lambda_;
  double cost_;
  Triplets triplets_;
  Eigen::SparseMatrix<double> H_;
  Eigen::VectorXd b_;
  Eigen::VectorXd diagonal_;
  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver_;
  std::vector<Eigen::Affine3d> backup_;
};

} // namespace

Matrix6d adjoint(const Eigen::Affine3d &pose) {
  const Eigen::Matrix3d R = pose.linear();
  const Eigen::Vector3d t = pose.translation();
  Matrix6d ad = Matrix6d::Zero();
  ad.topLeftCorner<3, 3>() = R;
  ad.topRightCorner<3, 3>() = hat<double>(t) * R;
  ad.bottomRightCorner<3, 3>() = R;
  return ad;
}

Matrix6d leftJacobianInverse(const Vector6d &xi) {
  const Eigen::Vector3d rho = xi.head<3>();
  const Eigen::Vector3d omega = xi.tail<3>();
  const Eigen::Matrix3d J_inv = leftJacobianInverseSO3(omega);
  Matrix6d result = Matrix6d::Zero();
  result.topLeftCorner<3, 3>() = J_inv;
  result.topRightCorner<3, 3>() = -J_inv * couplingQ(rho, omega) * J_inv;
  result.bottomRightCorner<3, 3>() = J_inv;
  return result;
}

EdgeLinearization linearizeEdge(const Eigen::Affine3d &from,
                                const Eigen::Affine3d &to,
                                const Eigen::Affine3d &measured) {
  EdgeLinearization out;
  out.residual = se3Log(
      Eigen::Affine3d(inverseRigid(measured) * (inverseRigid(from) * to)));
  // Perturbing T_j on the left by exp(d) turns the error E into
  // exp(Ad((T_i Z)^-1) d) * E, and T_i by exp(d) into exp(-Ad(...) d) * E.
  const Matrix6d jacobian =
      leftJacobianInverse(out.residual) *
      adjoint(Eigen::Affine3d(inverseRigid(Eigen::Affine3d(from * measured))));
  out.jacobian_to = jacobian;
  out.jacobian_from = -jacobian;
  return out;
}

double poseGraphCost(const PoseGraph &graph, double huber_threshold) {
  return graphCost(graph, huber_threshold);
}

OptimizerResult optimizePoseGraph(PoseGraph &graph,
                                  const OptimizerOptions &options) {
  OptimizerResult result;
  const double cost = graphCost(graph, options.huber_threshold);
  result.initial_cost = cost;
  result.final_cost = cost;
  if (graph.keyframes.size() < 2 || graph.edges.empty()) {
    result.converged = true;
    return result;
  }

  LevenbergMarquardt solver(graph, options.huber_threshold,
                            options.initial_lambda, cost);
  for (unsigned iteration = 0; iteration < options.max_iterations;
       ++iteration) {
    solver.linearize();
    // Raise the damping until the cost goes down.
    std::optional<double> step_norm;
    for (int attempt = 0; attempt < 12 && !step_norm; ++attempt) {
      step_norm = solver.tryDampedStep();
    }
    result.iterations = iteration + 1;
    result.final_cost = solver.cost();
    if (!step_norm || *step_norm < 1e-10) {
      // No step lowers the cost any more: at a minimum to working precision.
      result.converged = true;
      break;
    }
  }
  return result;
}

EdgeResidual edgeResidualNorms(const PoseGraph &graph, const PoseEdge &edge) {
  const Vector6d r = edgeResidual(graph, edge);
  return {r.head<3>().norm(), r.tail<3>().norm()};
}

namespace {

void accumulate(EdgeGroupStats &stats, const EdgeResidual &residual,
                double &sum_t2, double &sum_r2) {
  ++stats.count;
  stats.max_translation_m =
      std::max(stats.max_translation_m, residual.translation_m);
  stats.max_rotation_rad =
      std::max(stats.max_rotation_rad, residual.rotation_rad);
  sum_t2 += residual.translation_m * residual.translation_m;
  sum_r2 += residual.rotation_rad * residual.rotation_rad;
}

void finish(EdgeGroupStats &stats, double sum_t2, double sum_r2) {
  if (stats.count > 0) {
    const auto n = static_cast<double>(stats.count);
    stats.rms_translation_m = std::sqrt(sum_t2 / n);
    stats.rms_rotation_rad = std::sqrt(sum_r2 / n);
  }
}

} // namespace

GraphErrorStats graphErrorStats(const PoseGraph &graph) {
  GraphErrorStats stats;
  double odom_t2 = 0.0, odom_r2 = 0.0, loop_t2 = 0.0, loop_r2 = 0.0;
  for (std::size_t k = 0; k < graph.edges.size(); ++k) {
    const PoseEdge &edge = graph.edges[k];
    const Vector6d r = edgeResidual(graph, edge);
    const EdgeResidual residual{r.head<3>().norm(), r.tail<3>().norm()};
    if (edge.kind == EdgeKind::Loop) {
      accumulate(stats.loop, residual, loop_t2, loop_r2);
    } else {
      accumulate(stats.odometry, residual, odom_t2, odom_r2);
    }
    const double sigmas = std::sqrt(std::max(0.0, r.dot(edge.information * r)));
    if (stats.worst_edge == GraphErrorStats::kNoEdge ||
        sigmas > stats.worst_sigmas) {
      stats.worst_edge = k;
      stats.worst_sigmas = sigmas;
    }
  }
  finish(stats.odometry, odom_t2, odom_r2);
  finish(stats.loop, loop_t2, loop_r2);
  return stats;
}

double normalizedChiSquared(double cost, std::size_t edges) {
  return edges == 0 ? 0.0 : 2.0 * cost / (6.0 * static_cast<double>(edges));
}

PoseDelta poseDelta(const Eigen::Affine3d &from, const Eigen::Affine3d &to) {
  const Eigen::Vector3d moved = to.translation() - from.translation();
  const Eigen::Matrix3d relative = from.linear().transpose() * to.linear();
  return {moved.norm(), Eigen::AngleAxisd(relative).angle()};
}

LargestPoseChange largestPoseChange(const std::vector<Eigen::Affine3d> &before,
                                    const PoseGraph &after) {
  LargestPoseChange change;
  const std::size_t count = std::min(before.size(), after.keyframes.size());
  for (std::size_t k = 0; k < count; ++k) {
    const PoseDelta delta = poseDelta(before[k], after.keyframes[k].pose);
    if (delta.translation_m > change.max.translation_m) {
      change.max.translation_m = delta.translation_m;
      change.translation_keyframe = k;
    }
    if (delta.rotation_rad > change.max.rotation_rad) {
      change.max.rotation_rad = delta.rotation_rad;
      change.rotation_keyframe = k;
    }
  }
  return change;
}

} // namespace mslam
