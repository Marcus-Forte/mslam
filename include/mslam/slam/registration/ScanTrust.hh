#pragma once

#include "mslam/slam/SE3.hh"

#include <Eigen/Dense>
#include <cstddef>
#include <limits>

namespace mslam {

/// The point-to-plane information of a set of constraints at a pose: with q_k
/// the source point moved to the pose, n_k its map normal and r_k = d_k - n_k .
/// q_k its residual,
///
///     information = sum J_k^T J_k,  J_k = -[n_k^T, ((q_k - centre) x n_k)^T]
///     chi2 = sum r_k^2,              count = number of constraints
///
/// summed in constraint order. With centre = 0 the columns are the left
/// increment of SE3Manifold, [rho, omega] with plus(T, d) = se3Exp(d) * T; with
/// centre = the sensor position t they are the sensor-centred increment
/// [u, omega], u = rho + omega x t (the sensor position's change), in the map's
/// axes.
struct PlaneInformation {
  Matrix6d information = Matrix6d::Zero();
  double chi2 = 0.0;
  std::size_t count = 0;
};

/// The structure a set of point-to-plane constraints gives: the smallest
/// eigenvalue of the translation block of its information and of the rotation
/// block, each over the number of constraints.
struct InformationPerConstraint {
  double translation = 0.0; ///< dimensionless, at most 1/3 for unit normals
  double rotation = 0.0;    ///< m^2
};

/// The one definition of both figures: the localization start (its
/// `init_min_*_information` gates) and the scan trust use it. Not clamped, so
/// rounding can leave a free direction slightly below 0. @p count is above 0.
InformationPerConstraint informationPerConstraint(const Matrix6d &information,
                                                  std::size_t count);

/**
 * @brief How tightly one scan match fixes the sensor pose, from the scan's
 * constraints alone: no IMU term, so one meaning in every registration, and a
 * scan that matched almost nothing says so.
 *
 * With H the sensor-centred information, m the constraint count and
 * P = sigma0^2 H^-1, sigma0^2 = chi2 / (m - rank H) (the pseudo-inverse when H
 * is singular: an eigenvalue at or below 1e-12 of the largest is a free
 * direction). The sigmas are the square roots of the largest eigenvalue of the
 * position and of the rotation block of P, +infinity when a free direction has
 * a component in that block, and both +infinity when m <= rank H (no
 * constraints included). They are conditional on the map, taken as exact, and
 * optimistic (point residuals are correlated): for comparing scans, not an
 * absolute error.
 */
struct ScanTrust {
  double position_sigma_m = std::numeric_limits<double>::infinity();
  double rotation_sigma_rad = std::numeric_limits<double>::infinity();
  /// informationPerConstraint() of H over m, clamped at 0; the figures
  /// InitialAlignment's *_information hold.
  double translation_information = 0.0;
  double rotation_information = 0.0;
  /// m > rank H: there are residuals left to estimate the noise from. False
  /// makes the sigmas infinite, whatever the structure.
  bool noise_estimated = false;
};

/// The trust of a scan whose constraints give @p lidar, sensor-centred
/// (IcpWorkspace::informationAfter() with the sensor position as centre).
ScanTrust scanTrust(const PlaneInformation &lidar);

} // namespace mslam
