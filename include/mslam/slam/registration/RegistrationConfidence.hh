#pragma once

#include <Eigen/Dense>
#include <array>
#include <cmath>
#include <cstddef>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace mslam {

class ImuPreintegrationFactor;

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
  Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Zero();
  double chi2 = 0.0;
  std::size_t count = 0;
};

/// The IMU preintegration factor of a registration linearized at its final
/// state: residual (rows 0..14 preintegration, 15..23 the prior on v_i, bg_i,
/// ba_i; whitened and weighted as in the cost) and jacobian, residual-major,
/// with respect to the factor's 24-dimensional step [rho, omega | dv_j, dbg_j,
/// dba_j | dv_i, dbg_i, dba_i] (left increment on pose_j, map origin).
struct ImuFactorLinearization {
  static constexpr int kDim = 24;
  static constexpr int kPreintegrationRows = 15;
  Eigen::Matrix<double, kDim, 1> residual =
      Eigen::Matrix<double, kDim, 1>::Zero();
  Eigen::Matrix<double, kDim, kDim> jacobian =
      Eigen::Matrix<double, kDim, kDim>::Zero();
};

/// Evaluates @p factor's residual() and jacobian() at the state @p x
/// (ImuPreintegrationFactor::kAmbientDim values) with the previous state
/// @p input (kInputDim values). Reads only; @p factor is the caller's copy.
ImuFactorLinearization linearizeImuFactor(const ImuPreintegrationFactor &factor,
                                          const double *x, const double *input);

/// The names of the groups the registrations build. A new sensor brings its own
/// name; nothing downstream (proto, log, viewer) needs to know it.
inline constexpr std::string_view kLidarGroup = "lidar";
inline constexpr std::string_view kImuGroup = "imu";
inline constexpr std::string_view kImuPriorGroup = "imu_prior";

/// How the columns of a GroupInformation's pose block are parametrised.
enum class GroupFrame {
  /// The optimizer's left increment [rho, omega] (T <- se3Exp(d) T), turning
  /// about the map origin: what a model's jacobian in the optimizer's step
  /// gives. A body-frame jacobian (a right increment, sensor axes, as a wheel
  /// odometry model naturally has) must be converted to this first: it is not
  /// CentredAtPose, which keeps the map axes.
  LeftIncrement,
  /// Centred at the pose given to confidence(), in the MAP's axes: [u, omega]
  /// with u = rho + omega x t, t = pose.translation() (what
  /// IcpWorkspace::informationAfter gives with that centre). Taken as is,
  /// which stays well conditioned far from the origin. The centre is implicit:
  /// information centred elsewhere is silently wrong.
  CentredAtPose,
};

/// One residual group of a registration in information form, which is all the
/// confidence needs (docs/arch.md, "Confidence", "Adding a sensor"):
/// information = J^T J of its residuals, whitened and weighted exactly as in
/// the cost, over the registration's tangent with the pose first ([rho, omega]
/// then whatever the state has after it); chi2 = |r|^2 with the same weights.
/// A pose-only group may give a 6 x 6 information, which is embedded.
struct GroupInformation {
  std::string name;
  Eigen::MatrixXd information;
  double chi2 = 0.0;
  std::size_t residuals = 0;
  GroupFrame frame = GroupFrame::LeftIncrement;
};

/// A group from its residual vector @p r and jacobian @p J (rows: residuals,
/// columns: the tangent, pose first, left increment): J^T J and |r|^2.
GroupInformation fromResiduals(std::string name,
                               const Eigen::Ref<const Eigen::VectorXd> &r,
                               const Eigen::Ref<const Eigen::MatrixXd> &J);

/// The LiDAR group (kLidarGroup, sensor-centred) of a PlaneInformation that
/// IcpWorkspace::informationAfter() gave with the sensor as centre.
GroupInformation lidarGroup(const PlaneInformation &lidar);

/// The IMU groups of a linearized factor: kImuGroup (the 15 preintegration
/// rows) and kImuPriorGroup (the 9 prior rows on v_i, bg_i, ba_i).
std::array<GroupInformation, 2> imuGroups(const ImuFactorLinearization &imu);

/// What one residual group contributes to a registration (docs/arch.md,
/// "Confidence"). share = tr(H^-1 H_s): the number of state dimensions the
/// group determines (the shares sum to the rank of H); pose_share = the part
/// of it in the 6 pose dimensions (the sum of the pose rows of diag(H^-1 H_s);
/// the pose shares of all groups sum to 6 when the pose is determined, and a
/// pose-only group's pose share is its share); redundancy = residuals - share;
/// consistency = (chi2 / redundancy) / variance factor, 0 when the redundancy
/// is below 1e-9 or the variance factor is 0.
///
/// Own information: the eigenvalues (ascending) and eigenvectors (columns,
/// sensor frame, largest component positive) of the translation and rotation
/// blocks of the group's own sensor-centred H_s, in sensor axes. Absolute
/// (cost units after whitening and weighting), not per residual: they say
/// which directions this sensor sees on its own, with the rest of the state
/// held fixed (for the IMU groups, conditional on velocity and biases).
struct ConfidenceGroup {
  std::string name;
  std::size_t residuals = 0;
  double chi2 = 0.0;
  double share = 0.0;
  double pose_share = 0.0;
  double redundancy = 0.0;
  double consistency = 0.0;
  Eigen::Vector3d translation_information = Eigen::Vector3d::Zero();
  Eigen::Matrix3d translation_directions = Eigen::Matrix3d::Zero();
  Eigen::Vector3d rotation_information = Eigen::Vector3d::Zero();
  Eigen::Matrix3d rotation_directions = Eigen::Matrix3d::Zero();
};

/**
 * @brief How well the last registration determined the pose: per residual
 * group (`groups`: the LiDAR's point-to-plane residuals, the IMU's
 * preintegration and its prior on the previous state's velocity and biases,
 * or whatever a registration supplies) the share of the state each determines
 * and its consistency, the variance factor, the pose covariance, and the
 * LiDAR's per-point localizability.
 *
 * Computed at the final state from the last round's constraints (the ones
 * Slam::lastFit() evaluates) and, on the IMU path, the factor; undamped, with
 * the weights of the cost (unit-weight LiDAR residuals, the IMU groups times
 * kImuWeight). It is a scan-to-map covariance: conditional on the map (taken as
 * exact) and on the previous pose (fixed in the IMU problem), and optimistic
 * because point residuals are correlated. Not calibrated (backlog.md, Step 3).
 * Computing it changes nothing in the solve.
 *
 * Frames: pose_covariance is in the optimizer's tangent, [rho, omega] of the
 * left increment T <- se3Exp(d) T, whose rotation turns about the map origin;
 * far from the origin its rho block is dominated by the lever arm. The
 * sensor_* figures are sensor-centred and in the sensor's axes:
 * [R^T (rho + omega x t), R^T omega] for the final pose (R, t), i.e. the
 * position and rotation errors of the sensor itself. The shares, redundancies,
 * consistencies and the variance factor do not depend on that choice.
 */
struct RegistrationConfidence {
  using Matrix6d = Eigen::Matrix<double, 6, 6>;

  /// False when the last round found no constraints (as RegistrationFit), when
  /// there is no redundancy left, or when a value is not finite.
  bool valid = false;
  /// H is numerically singular (eigenvalue <= 1e-12 of the largest): only on
  /// the LiDAR-only paths (floor only, a corridor); the null directions have
  /// an infinite sigma and the covariances hold the observable part
  /// (pseudo-inverse).
  bool degenerate = false;
  int dimension = 0; ///< tangent dimension: 24 (IMU path) or 6
  int rank = 0;      ///< numerical rank of H

  /// One per residual group, in the order the registration gave them (a
  /// handful: copying them is cheap).
  std::vector<ConfidenceGroup> groups;

  /// sigma0^2 = sum chi2 / sum redundancy. With unit-weight LiDAR residuals it
  /// is about the square of the final RMS (m^2).
  double variance_factor = 0.0;

  /// sigma0^2 [H^-1]_pose (the marginal: the pose block of the inverse), in
  /// [rho, omega] of the left increment (m, rad).
  Matrix6d pose_covariance = Matrix6d::Zero();
  /// The same, sensor-centred and in the sensor's axes ([position, rotation]).
  Matrix6d sensor_covariance = Matrix6d::Zero();

  /// The largest sigma of the sensor position (m) and rotation (rad), and the
  /// axis (sensor frame, unit, sign: largest component positive). +infinity
  /// when a null direction of a degenerate H has a component there.
  double sigma_translation_max = 0.0;
  Eigen::Vector3d sigma_translation_axis = Eigen::Vector3d::Zero();
  double sigma_rotation_max = 0.0;
  Eigen::Vector3d sigma_rotation_axis = Eigen::Vector3d::Zero();

  /// LiDAR localizability: the eigenvalues (ascending) of the translation and
  /// rotation blocks of the sensor-centred H_L, over the constraint count, as
  /// InitialAlignment's translation_information (dimensionless, <= 1/3 for
  /// unit normals) and rotation_information (m^2), and their eigenvectors
  /// (columns, sensor frame, sign: largest component positive). Zero without
  /// a LiDAR group.
  Eigen::Vector3d translation_information = Eigen::Vector3d::Zero();
  Eigen::Matrix3d translation_directions = Eigen::Matrix3d::Zero();
  Eigen::Vector3d rotation_information = Eigen::Vector3d::Zero();
  Eigen::Matrix3d rotation_directions = Eigen::Matrix3d::Zero();

  /// The group called @p name, or nullptr.
  const ConfidenceGroup *group(std::string_view name) const {
    for (const ConfidenceGroup &g : groups) {
      if (g.name == name) {
        return &g;
      }
    }
    return nullptr;
  }
  /// The LiDAR group; an empty one (all zero) when there is none.
  const ConfidenceGroup &lidar() const {
    static const ConfidenceGroup kNone{};
    const ConfidenceGroup *g = group(kLidarGroup);
    return g != nullptr ? *g : kNone;
  }
  /// sqrt(variance_factor), m.
  double sigma0() const { return std::sqrt(variance_factor); }
  double translationLocalizability() const {
    return translation_information(0);
  }
  double rotationLocalizability() const { return rotation_information(0); }
  /// The weakest LiDAR translation direction, sensor frame.
  Eigen::Vector3d weakestTranslationAxis() const {
    return translation_directions.col(0);
  }
};

/// The adjoint of @p T for the left increment in [rho, omega] order:
/// T se3Exp(d) = se3Exp(Ad d) T, Ad = [[R, [t]x R], [0, R]].
Eigen::Matrix<double, 6, 6> leftIncrementAdjoint(const Eigen::Affine3d &T);

/// A covariance of the left increment of a pose X, re-expressed for the pose
/// T X (the same uncertainty seen from another frame, e.g. the odom-frame pose
/// covariance as one of the map-frame pose T_map_odom X): Ad P Ad^T.
Eigen::Matrix<double, 6, 6>
transformPoseCovariance(const Eigen::Affine3d &T,
                        const Eigen::Matrix<double, 6, 6> &covariance);

/// The confidence of a registration from its residual groups at the final
/// @p pose: H = sum of the groups' information (sensor-centred first), its
/// inverse (eigen decomposition for a 6-dimensional problem, which can be
/// singular; Cholesky with the eigen decomposition as fallback above, where an
/// IMU prior keeps H full rank), then the shares, the variance factor, the
/// covariances and, from the group named kLidarGroup, the per-point
/// localizability. The tangent dimension is the largest group's; every group
/// must be that size or 6 x 6 (pose only, embedded). Invalid without a group
/// with residuals or without redundancy.
/// \throws std::invalid_argument for a group of another size, a non-square
/// information or a dimension below 6.
RegistrationConfidence confidence(std::span<const GroupInformation> groups,
                                  const Eigen::Affine3d &pose);

/// The confidence of a LiDAR-only (or dead-reckoning) registration: the LiDAR
/// group alone. @p lidar is sensor-centred (PlaneInformation with centre = the
/// translation of @p pose), @p pose the final pose. Invalid without
/// constraints.
RegistrationConfidence lidarConfidence(const PlaneInformation &lidar,
                                       const Eigen::Affine3d &pose);

/// The confidence of an IMU-path registration: the LiDAR group and the two IMU
/// groups over the 24 dimensions of ImuFactorLinearization. @p lidar as for
/// lidarConfidence(), @p imu at the final state, @p pose the final pose.
/// Invalid without LiDAR constraints.
RegistrationConfidence imuConfidence(const PlaneInformation &lidar,
                                     const ImuFactorLinearization &imu,
                                     const Eigen::Affine3d &pose);

} // namespace mslam
