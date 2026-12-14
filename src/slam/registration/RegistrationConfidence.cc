#include "mslam/slam/registration/RegistrationConfidence.hh"

#include "mslam/slam/registration/ImuPreintegrationFactor.hh"

#include <algorithm>
#include <cmath>
#include <limits>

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
template <int N> struct Inverted {
  Eigen::Matrix<double, N, N> inverse = Eigen::Matrix<double, N, N>::Zero();
  Eigen::Matrix<double, N, N> null_projector =
      Eigen::Matrix<double, N, N>::Zero();
  int rank = 0;
};

/// @p try_cholesky: H is expected to be full rank (the IMU path, where the
/// factor and the prior constrain every dimension); a Cholesky solve is then
/// enough and the eigen decomposition is the fallback.
template <int N>
Inverted<N> invert(const Eigen::Matrix<double, N, N> &H, bool try_cholesky) {
  using Matrix = Eigen::Matrix<double, N, N>;
  Inverted<N> out;
  if (try_cholesky) {
    const Eigen::LLT<Matrix> llt(H);
    if (llt.info() == Eigen::Success) {
      out.inverse = llt.solve(Matrix::Identity());
      if (out.inverse.allFinite()) {
        out.rank = N;
        return out;
      }
    }
  }
  const Eigen::SelfAdjointEigenSolver<Matrix> eigen(H);
  out.inverse.setZero();
  out.null_projector.setZero();
  const double largest = eigen.eigenvalues()(N - 1);
  for (int i = 0; i < N; ++i) {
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

ConfidenceGroup makeGroup(std::size_t residuals, double chi2, double share) {
  ConfidenceGroup group;
  group.residuals = residuals;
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
  const auto finite_group = [](const ConfidenceGroup &g) {
    return std::isfinite(g.chi2) && std::isfinite(g.share) &&
           std::isfinite(g.redundancy) && std::isfinite(g.consistency);
  };
  return finite_group(c.lidar) && finite_group(c.preintegration) &&
         finite_group(c.prior) && std::isfinite(c.variance_factor) &&
         c.pose_covariance.allFinite() && c.sensor_covariance.allFinite() &&
         c.translation_information.allFinite() &&
         c.rotation_information.allFinite() &&
         !std::isnan(c.sigma_translation_max) &&
         !std::isnan(c.sigma_rotation_max);
}

/// What both paths share once the groups are known: the variance factor, the
/// consistencies, the covariances, the sigmas and the localizability.
/// @p inverse_pose and @p null_pose are the pose blocks (sensor-centred, map
/// axes) of H's (pseudo-)inverse and null projector; @p lidar_centred is H_L
/// in the same coordinates.
void finish(RegistrationConfidence &c, const Matrix6d &inverse_pose,
            const Matrix6d &null_pose, const Matrix6d &lidar_centred,
            const Eigen::Affine3d &pose) {
  const double redundancy =
      c.lidar.redundancy + c.preintegration.redundancy + c.prior.redundancy;
  if (!(redundancy > kMinRedundancy)) {
    return; // invalid: nothing left to estimate the variance factor from
  }
  const double chi2 = c.lidar.chi2 + c.preintegration.chi2 + c.prior.chi2;
  c.variance_factor = chi2 / redundancy;
  setConsistency(c.lidar, c.variance_factor);
  setConsistency(c.preintegration, c.variance_factor);
  setConsistency(c.prior, c.variance_factor);

  // Not auto: no binding to a block of a temporary (AGENTS.md).
  const Eigen::Matrix3d R = pose.linear();
  const Eigen::Vector3d t = pose.translation();

  // Sensor-centred [u, omega] -> left increment [rho, omega]: rho = u - omega
  // x t = u + [t]x omega.
  Matrix6d centred_to_left = Matrix6d::Identity();
  centred_to_left.topRightCorner<3, 3>() = skew(t);
  const Matrix6d centred = c.variance_factor * inverse_pose;
  c.pose_covariance = centred_to_left * centred * centred_to_left.transpose();

  // Map axes -> sensor axes: R^T on both 3-blocks.
  Matrix6d to_sensor = Matrix6d::Zero();
  to_sensor.topLeftCorner<3, 3>() = R.transpose();
  to_sensor.bottomRightCorner<3, 3>() = R.transpose();
  c.sensor_covariance = to_sensor * centred * to_sensor.transpose();
  const Matrix6d null_sensor = to_sensor * null_pose * to_sensor.transpose();

  largestSigma(c.sensor_covariance.topLeftCorner<3, 3>(),
               null_sensor.topLeftCorner<3, 3>(), c.sigma_translation_max,
               c.sigma_translation_axis);
  largestSigma(c.sensor_covariance.bottomRightCorner<3, 3>(),
               null_sensor.bottomRightCorner<3, 3>(), c.sigma_rotation_max,
               c.sigma_rotation_axis);

  const double count = static_cast<double>(c.lidar.residuals);
  const Matrix6d lidar_sensor =
      to_sensor * lidar_centred * to_sensor.transpose();
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> translation(
      lidar_sensor.topLeftCorner<3, 3>());
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> rotation(
      lidar_sensor.bottomRightCorner<3, 3>());
  // A PSD block's smallest eigenvalue can come out at -1e-17: clamp at 0.
  c.translation_information = translation.eigenvalues().cwiseMax(0.0) / count;
  c.translation_directions = canonicalColumns(translation.eigenvectors());
  c.rotation_information = rotation.eigenvalues().cwiseMax(0.0) / count;
  c.rotation_directions = canonicalColumns(rotation.eigenvectors());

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

RegistrationConfidence lidarConfidence(const PlaneInformation &lidar,
                                       const Eigen::Affine3d &pose) {
  RegistrationConfidence c;
  c.dimension = 6;
  if (lidar.count == 0) {
    return c;
  }
  const Inverted<6> inverted = invert<6>(lidar.information, false);
  c.rank = inverted.rank;
  c.degenerate = inverted.rank < 6;
  // tr(H^+ H) is the rank.
  c.lidar = makeGroup(lidar.count, lidar.chi2,
                      (inverted.inverse * lidar.information).trace());
  finish(c, inverted.inverse, inverted.null_projector, lidar.information, pose);
  return c;
}

RegistrationConfidence imuConfidence(const PlaneInformation &lidar,
                                     const ImuFactorLinearization &imu,
                                     const Eigen::Affine3d &pose) {
  RegistrationConfidence c;
  c.dimension = kImuDim;
  if (lidar.count == 0) {
    return c;
  }
  // The factor's pose columns are in the left increment; in the sensor-centred
  // step [u, omega] (rho = u + [t]x omega) the omega columns become
  // J_rho [t]x + J_omega.
  const Eigen::Vector3d t = pose.translation();
  Eigen::Matrix<double, kImuDim, kImuDim> J = imu.jacobian;
  J.middleCols<3>(3) += imu.jacobian.leftCols<3>() * skew(t);

  constexpr int kRowsI = ImuFactorLinearization::kPreintegrationRows;
  constexpr int kRowsP = kImuDim - kRowsI;
  const auto J_I = J.topRows<kRowsI>();
  const auto J_P = J.bottomRows<kRowsP>();
  MatrixImu H_I = MatrixImu::Zero();
  H_I.noalias() = J_I.transpose() * J_I;
  MatrixImu H_P = MatrixImu::Zero();
  H_P.noalias() = J_P.transpose() * J_P;
  MatrixImu H = H_I + H_P;
  H.topLeftCorner<6, 6>() += lidar.information;

  const Inverted<kImuDim> inverted = invert<kImuDim>(H, true);
  c.rank = inverted.rank;
  c.degenerate = inverted.rank < kImuDim;
  const double share_L = inverted.inverse.topLeftCorner<6, 6>()
                             .cwiseProduct(lidar.information)
                             .sum();
  const double share_I = inverted.inverse.cwiseProduct(H_I).sum();
  const double share_P = inverted.inverse.cwiseProduct(H_P).sum();
  c.lidar = makeGroup(lidar.count, lidar.chi2, share_L);
  c.preintegration =
      makeGroup(kRowsI, imu.residual.head<kRowsI>().squaredNorm(), share_I);
  c.prior =
      makeGroup(kRowsP, imu.residual.tail<kRowsP>().squaredNorm(), share_P);
  finish(c, inverted.inverse.topLeftCorner<6, 6>(),
         inverted.null_projector.topLeftCorner<6, 6>(), lidar.information,
         pose);
  return c;
}

} // namespace mslam
