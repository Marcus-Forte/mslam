#include "mslam/slam/registration/RegistrationConfidence.hh"

#include "mslam/slam/registration/ImuPreintegrationFactor.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace mslam {

static_assert(ImuFactorLinearization::kDim ==
                  ImuPreintegrationFactor::kTangentDim,
              "ImuFactorLinearization follows the factor's step");
static_assert(ImuFactorLinearization::kDim ==
                  ImuPreintegrationFactor::kResidualDim,
              "ImuFactorLinearization follows the factor's residual");
static_assert(ImuFactorLinearization::kPreintegrationRows ==
              ImuPreintegrationFactor::kPreintegrationResidualDim);

namespace {

using Matrix6d = Eigen::Matrix<double, 6, 6>;
constexpr int kImuDim = ImuFactorLinearization::kDim;
using MatrixImu = Eigen::Matrix<double, kImuDim, kImuDim>;

/// An eigenvalue at or below this fraction of the largest is a null direction.
constexpr double kNullTolerance = 1e-12;
/// Below this a group has no redundancy to judge its consistency by.
constexpr double kMinRedundancy = 1e-9;
/// A null direction with a component above this in the translation (rotation)
/// part makes the sensor's translation (rotation) sigma infinite.
constexpr double kNullComponent = 1e-6;

Eigen::Matrix3d skew(const Eigen::Vector3d &v) {
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return m;
}

/// Unit vector with its largest component made positive (an eigenvector's sign
/// is arbitrary; this one is stable for printing).
Eigen::Vector3d canonical(const Eigen::Vector3d &v) {
  Eigen::Index largest = 0;
  v.cwiseAbs().maxCoeff(&largest);
  return v(largest) < 0.0 ? Eigen::Vector3d(-v) : v;
}

Eigen::Matrix3d canonicalColumns(const Eigen::Matrix3d &m) {
  Eigen::Matrix3d out;
  for (int i = 0; i < 3; ++i) {
    out.col(i) = canonical(m.col(i));
  }
  return out;
}

/// The inverse of a symmetric positive semi-definite H, or its pseudo-inverse
/// when singular, with the projector onto the null space.
struct Inverted {
  Eigen::MatrixXd inverse;
  Eigen::MatrixXd null_projector;
  int rank = 0;
};

/// @p try_cholesky: H is expected to be full rank (the IMU path, where the
/// factor and the prior constrain every dimension); a Cholesky solve is then
/// enough and the eigen decomposition is the fallback.
Inverted invert(const Eigen::MatrixXd &H, bool try_cholesky) {
  const Eigen::Index n = H.rows();
  Inverted out;
  out.inverse = Eigen::MatrixXd::Zero(n, n);
  out.null_projector = Eigen::MatrixXd::Zero(n, n);
  if (try_cholesky) {
    const Eigen::LLT<Eigen::MatrixXd> llt(H);
    if (llt.info() == Eigen::Success) {
      out.inverse = llt.solve(Eigen::MatrixXd::Identity(n, n));
      if (out.inverse.allFinite()) {
        out.rank = static_cast<int>(n);
        return out;
      }
      out.inverse.setZero();
    }
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigen(H);
  const double largest = eigen.eigenvalues()(n - 1);
  for (Eigen::Index i = 0; i < n; ++i) {
    const double value = eigen.eigenvalues()(i);
    const auto v = eigen.eigenvectors().col(i);
    if (largest > 0.0 && value > kNullTolerance * largest) {
      out.inverse.noalias() += (v / value) * v.transpose();
      ++out.rank;
    } else {
      out.null_projector.noalias() += v * v.transpose();
    }
  }
  return out;
}

ConfidenceGroup makeGroup(std::string name, std::size_t residuals, double chi2,
                          double share, double pose_share) {
  ConfidenceGroup group;
  group.name = std::move(name);
  group.residuals = residuals;
  group.pose_share = pose_share;
  group.chi2 = chi2;
  group.share = share;
  group.redundancy = static_cast<double>(residuals) - share;
  return group;
}

void setConsistency(ConfidenceGroup &group, double variance_factor) {
  group.consistency = group.redundancy > kMinRedundancy && variance_factor > 0.0
                          ? (group.chi2 / group.redundancy) / variance_factor
                          : 0.0;
}

/// Largest eigenvalue's sqrt and its axis of a symmetric 3x3 covariance block;
/// +infinity (with the null space's main axis) when @p null_block, the same
/// block of the null-space projector, has a component above kNullComponent.
void largestSigma(const Eigen::Matrix3d &covariance,
                  const Eigen::Matrix3d &null_block, double &sigma,
                  Eigen::Vector3d &axis) {
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> null_eigen(null_block);
  if (null_eigen.eigenvalues()(2) > kNullComponent) {
    sigma = std::numeric_limits<double>::infinity();
    axis = canonical(null_eigen.eigenvectors().col(2));
    return;
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(covariance);
  sigma = std::sqrt(std::max(eigen.eigenvalues()(2), 0.0));
  axis = canonical(eigen.eigenvectors().col(2));
}

bool allFinite(const RegistrationConfidence &c) {
  for (const ConfidenceGroup &g : c.groups) {
    if (!(std::isfinite(g.chi2) && std::isfinite(g.share) &&
          std::isfinite(g.pose_share) && std::isfinite(g.redundancy) &&
          std::isfinite(g.consistency) &&
          g.translation_information.allFinite() &&
          g.rotation_information.allFinite())) {
      return false;
    }
  }
  return std::isfinite(c.variance_factor) && c.pose_covariance.allFinite() &&
         c.sensor_covariance.allFinite() &&
         c.translation_information.allFinite() &&
         c.rotation_information.allFinite() &&
         !std::isnan(c.sigma_translation_max) &&
         !std::isnan(c.sigma_rotation_max);
}

/// Eigenvalues (ascending, clamped at 0) and canonical eigenvectors of a
/// symmetric 3x3 block.
void eigenBlock(const Eigen::Matrix3d &block, Eigen::Vector3d &values,
                Eigen::Matrix3d &directions) {
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(block);
  // A PSD block's smallest eigenvalue can come out at -1e-17: clamp at 0.
  values = eigen.eigenvalues().cwiseMax(0.0);
  directions = canonicalColumns(eigen.eigenvectors());
}

/// The map-axes -> sensor-axes rotation of a 6-vector [position, rotation].
Matrix6d toSensorAxes(const Eigen::Matrix3d &R) {
  Matrix6d to_sensor = Matrix6d::Zero();
  to_sensor.topLeftCorner<3, 3>() = R.transpose();
  to_sensor.bottomRightCorner<3, 3>() = R.transpose();
  return to_sensor;
}

/// A group's information in the sensor-centred step, n x n: B^T H B with B the
/// identity except the pose block [[I, [t]x], [0, I]] (rho = u + [t]x omega),
/// so the columns of J become J B (omega columns J_rho [t]x + J_omega). A
/// pose-only 6 x 6 information is embedded at the top left.
Eigen::MatrixXd sensorCentred(const GroupInformation &group, Eigen::Index n,
                              const Eigen::Vector3d &t) {
  const Eigen::Index m = group.information.rows();
  Eigen::MatrixXd centred = Eigen::MatrixXd::Zero(n, n);
  if (group.frame == GroupFrame::SensorCentred) {
    centred.topLeftCorner(m, m) = group.information;
    return centred;
  }
  // The same product as J B, written on the information: only the omega rows
  // and columns change.
  Eigen::MatrixXd B = Eigen::MatrixXd::Identity(m, m);
  B.block<3, 3>(0, 3) = skew(t);
  centred.topLeftCorner(m, m).noalias() = B.transpose() * group.information * B;
  return centred;
}

/// What every path shares once the groups are known: the variance factor, the
/// consistencies, the covariances, the sigmas, the groups' own information and
/// the LiDAR localizability. @p inverse_pose and @p null_pose are the pose
/// blocks (sensor-centred, map axes) of H's (pseudo-)inverse and null
/// projector; @p centred the groups' sensor-centred information (n x n, same
/// order as c.groups).
void finish(RegistrationConfidence &c, const Matrix6d &inverse_pose,
            const Matrix6d &null_pose,
            const std::vector<Eigen::MatrixXd> &centred,
            const Eigen::Affine3d &pose) {
  double redundancy = 0.0;
  double chi2 = 0.0;
  for (const ConfidenceGroup &g : c.groups) {
    redundancy += g.redundancy;
    chi2 += g.chi2;
  }
  if (!(redundancy > kMinRedundancy)) {
    return; // invalid: nothing left to estimate the variance factor from
  }
  c.variance_factor = chi2 / redundancy;
  for (ConfidenceGroup &g : c.groups) {
    setConsistency(g, c.variance_factor);
  }

  // Not auto: no binding to a block of a temporary (AGENTS.md).
  const Eigen::Matrix3d R = pose.linear();
  const Eigen::Vector3d t = pose.translation();

  // Sensor-centred [u, omega] -> left increment [rho, omega]: rho = u - omega
  // x t = u + [t]x omega.
  Matrix6d centred_to_left = Matrix6d::Identity();
  centred_to_left.topRightCorner<3, 3>() = skew(t);
  const Matrix6d covariance = c.variance_factor * inverse_pose;
  c.pose_covariance =
      centred_to_left * covariance * centred_to_left.transpose();

  // Map axes -> sensor axes: R^T on both 3-blocks.
  const Matrix6d to_sensor = toSensorAxes(R);
  c.sensor_covariance = to_sensor * covariance * to_sensor.transpose();
  const Matrix6d null_sensor = to_sensor * null_pose * to_sensor.transpose();

  largestSigma(c.sensor_covariance.topLeftCorner<3, 3>(),
               null_sensor.topLeftCorner<3, 3>(), c.sigma_translation_max,
               c.sigma_translation_axis);
  largestSigma(c.sensor_covariance.bottomRightCorner<3, 3>(),
               null_sensor.bottomRightCorner<3, 3>(), c.sigma_rotation_max,
               c.sigma_rotation_axis);

  for (std::size_t k = 0; k < c.groups.size(); ++k) {
    ConfidenceGroup &g = c.groups[k];
    const Matrix6d own = centred[k].topLeftCorner<6, 6>();
    const Matrix6d own_sensor = to_sensor * own * to_sensor.transpose();
    eigenBlock(own_sensor.topLeftCorner<3, 3>(), g.translation_information,
               g.translation_directions);
    eigenBlock(own_sensor.bottomRightCorner<3, 3>(), g.rotation_information,
               g.rotation_directions);
    if (g.name == kLidarGroup && g.residuals > 0) {
      // The per-point localizability (InitialAlignment's definition).
      const double count = static_cast<double>(g.residuals);
      c.translation_information = g.translation_information / count;
      c.translation_directions = g.translation_directions;
      c.rotation_information = g.rotation_information / count;
      c.rotation_directions = g.rotation_directions;
    }
  }

  c.valid = allFinite(c);
}

} // namespace

Matrix6d leftIncrementAdjoint(const Eigen::Affine3d &T) {
  const Eigen::Matrix3d R = T.linear();
  const Eigen::Vector3d t = T.translation();
  Matrix6d adjoint = Matrix6d::Zero();
  adjoint.topLeftCorner<3, 3>() = R;
  adjoint.topRightCorner<3, 3>() = skew(t) * R;
  adjoint.bottomRightCorner<3, 3>() = R;
  return adjoint;
}

Matrix6d transformPoseCovariance(const Eigen::Affine3d &T,
                                 const Matrix6d &covariance) {
  const Matrix6d adjoint = leftIncrementAdjoint(T);
  return adjoint * covariance * adjoint.transpose();
}

ImuFactorLinearization linearizeImuFactor(const ImuPreintegrationFactor &factor,
                                          const double *x,
                                          const double *input) {
  ImuFactorLinearization out;
  factor.residual(x, input, nullptr, out.residual.data());
  // The factor writes the jacobian transposed (step-major).
  MatrixImu transposed;
  factor.jacobian(x, input, nullptr, transposed.data());
  out.jacobian = transposed.transpose();
  return out;
}

GroupInformation fromResiduals(std::string name,
                               const Eigen::Ref<const Eigen::VectorXd> &r,
                               const Eigen::Ref<const Eigen::MatrixXd> &J) {
  if (r.size() != J.rows()) {
    throw std::invalid_argument("fromResiduals: " + name + ": " +
                                std::to_string(r.size()) + " residuals, " +
                                std::to_string(J.rows()) + " jacobian rows");
  }
  GroupInformation group;
  group.name = std::move(name);
  group.information.noalias() = J.transpose() * J;
  group.chi2 = r.squaredNorm();
  group.residuals = static_cast<std::size_t>(r.size());
  return group;
}

GroupInformation lidarGroup(const PlaneInformation &lidar) {
  GroupInformation group;
  group.name = std::string(kLidarGroup);
  group.information = lidar.information;
  group.chi2 = lidar.chi2;
  group.residuals = lidar.count;
  group.frame = GroupFrame::SensorCentred;
  return group;
}

std::array<GroupInformation, 2> imuGroups(const ImuFactorLinearization &imu) {
  constexpr int kRowsI = ImuFactorLinearization::kPreintegrationRows;
  constexpr int kRowsP = kImuDim - kRowsI;
  return {fromResiduals(std::string(kImuGroup), imu.residual.head<kRowsI>(),
                        imu.jacobian.topRows<kRowsI>()),
          fromResiduals(std::string(kImuPriorGroup),
                        imu.residual.tail<kRowsP>(),
                        imu.jacobian.bottomRows<kRowsP>())};
}

RegistrationConfidence confidence(std::span<const GroupInformation> groups,
                                  const Eigen::Affine3d &pose) {
  Eigen::Index n = 0;
  for (const GroupInformation &g : groups) {
    if (g.information.rows() != g.information.cols()) {
      throw std::invalid_argument("confidence: group " + g.name +
                                  ": information is not square");
    }
    n = std::max(n, g.information.rows());
  }
  RegistrationConfidence c;
  c.dimension = static_cast<int>(n);
  if (groups.empty()) {
    return c;
  }
  if (n < 6) {
    throw std::invalid_argument(
        "confidence: the tangent must have the 6 pose dimensions first");
  }
  for (const GroupInformation &g : groups) {
    if (g.information.rows() != n && g.information.rows() != 6) {
      throw std::invalid_argument(
          "confidence: group " + g.name + " is " +
          std::to_string(g.information.rows()) + "-dimensional, the tangent " +
          std::to_string(n) + " (or 6 for a pose-only group)");
    }
  }
  const bool any_residuals =
      std::any_of(groups.begin(), groups.end(),
                  [](const GroupInformation &g) { return g.residuals > 0; });
  if (!any_residuals) {
    return c;
  }

  const Eigen::Vector3d t = pose.translation();
  std::vector<Eigen::MatrixXd> centred;
  centred.reserve(groups.size());
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(n, n);
  for (const GroupInformation &g : groups) {
    centred.push_back(sensorCentred(g, n, t));
    H += centred.back();
  }

  // A 6-dimensional problem (the LiDAR alone) can be singular: eigen
  // decomposition. Above, an IMU prior keeps H full rank: Cholesky first.
  const Inverted inverted = invert(H, n > 6);
  c.rank = inverted.rank;
  c.degenerate = inverted.rank < n;
  c.groups.reserve(groups.size());
  for (std::size_t k = 0; k < groups.size(); ++k) {
    // tr(H^-1 H_s) and its pose rows (H_s symmetric: the rows equal the
    // columns).
    const Eigen::MatrixXd &H_s = centred[k];
    const double share = inverted.inverse.cwiseProduct(H_s).sum();
    const double pose_share =
        inverted.inverse.topRows<6>().cwiseProduct(H_s.topRows<6>()).sum();
    c.groups.push_back(makeGroup(groups[k].name, groups[k].residuals,
                                 groups[k].chi2, share, pose_share));
  }
  const Matrix6d inverse_pose = inverted.inverse.topLeftCorner<6, 6>();
  const Matrix6d null_pose = inverted.null_projector.topLeftCorner<6, 6>();
  finish(c, inverse_pose, null_pose, centred, pose);
  return c;
}

RegistrationConfidence lidarConfidence(const PlaneInformation &lidar,
                                       const Eigen::Affine3d &pose) {
  if (lidar.count == 0) {
    RegistrationConfidence c;
    c.dimension = 6;
    return c;
  }
  const std::array<GroupInformation, 1> groups{lidarGroup(lidar)};
  return confidence(groups, pose);
}

RegistrationConfidence imuConfidence(const PlaneInformation &lidar,
                                     const ImuFactorLinearization &imu,
                                     const Eigen::Affine3d &pose) {
  if (lidar.count == 0) {
    RegistrationConfidence c;
    c.dimension = kImuDim;
    return c;
  }
  auto [preintegration, prior] = imuGroups(imu);
  const std::array<GroupInformation, 3> groups{
      lidarGroup(lidar), std::move(preintegration), std::move(prior)};
  return confidence(groups, pose);
}

} // namespace mslam
