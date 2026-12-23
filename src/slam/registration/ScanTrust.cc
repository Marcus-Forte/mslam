#include "mslam/slam/registration/ScanTrust.hh"

#include <algorithm>
#include <cmath>

namespace mslam {

namespace {

/// An eigenvalue at or below this fraction of the largest is a null direction.
constexpr double kNullTolerance = 1e-12;
/// A null direction with a component above this in the position (rotation)
/// part makes the position (rotation) sigma infinite.
constexpr double kNullComponent = 1e-6;

/// The inverse of a symmetric positive semi-definite H, or its pseudo-inverse
/// when singular, with the projector onto the null space.
struct Inverted {
  Matrix6d inverse = Matrix6d::Zero();
  Matrix6d null_projector = Matrix6d::Zero();
  int rank = 0;
};

Inverted invert(const Matrix6d &H) {
  Inverted out;
  const Eigen::SelfAdjointEigenSolver<Matrix6d> eigen(H);
  const double largest = eigen.eigenvalues()(5);
  for (int i = 0; i < 6; ++i) {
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

/// Ascending.
Eigen::Vector3d eigenvalues(const Eigen::Matrix3d &block) {
  return Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(block,
                                                        Eigen::EigenvaluesOnly)
      .eigenvalues();
}

/// The largest sigma of a 3x3 covariance block; +infinity when @p null_block,
/// the same block of the null-space projector, has a component.
double largestSigma(const Eigen::Matrix3d &covariance,
                    const Eigen::Matrix3d &null_block) {
  if (eigenvalues(null_block)(2) > kNullComponent) {
    return std::numeric_limits<double>::infinity();
  }
  return std::sqrt(std::max(eigenvalues(covariance)(2), 0.0));
}

} // namespace

InformationPerConstraint informationPerConstraint(const Matrix6d &information,
                                                  std::size_t count) {
  const double constraints = static_cast<double>(count);
  return {eigenvalues(information.topLeftCorner<3, 3>())(0) / constraints,
          eigenvalues(information.bottomRightCorner<3, 3>())(0) / constraints};
}

ScanTrust scanTrust(const PlaneInformation &lidar) {
  const Matrix6d &H = lidar.information;
  ScanTrust out;
  if (lidar.count == 0 || !H.allFinite() || !std::isfinite(lidar.chi2)) {
    return out;
  }
  // The blocks stay in the map's axes: a rotation into the sensor's would not
  // change their eigenvalues.
  // A PSD block's smallest eigenvalue can come out at -1e-17: clamp at 0.
  const InformationPerConstraint structure =
      informationPerConstraint(H, lidar.count);
  out.translation_information = std::max(structure.translation, 0.0);
  out.rotation_information = std::max(structure.rotation, 0.0);

  const Inverted inverted = invert(H);
  const auto rank = static_cast<std::size_t>(inverted.rank);
  if (lidar.count <= rank) {
    return out;
  }
  out.noise_estimated = true;
  const double variance = lidar.chi2 / static_cast<double>(lidar.count - rank);
  const Matrix6d covariance = variance * inverted.inverse;
  out.position_sigma_m =
      largestSigma(covariance.topLeftCorner<3, 3>(),
                   inverted.null_projector.topLeftCorner<3, 3>());
  out.rotation_sigma_rad =
      largestSigma(covariance.bottomRightCorner<3, 3>(),
                   inverted.null_projector.bottomRightCorner<3, 3>());
  return out;
}

} // namespace mslam
