#pragma once

#include "msensor/interface/IImu.hh"
#include "mslam/common/Points.hh"

#include <Eigen/Dense>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace spdlog {
class logger;
} // namespace spdlog

namespace mslam {

// Every function here expresses the points in the sensor frame at the scan end
// (ScanTiming.hh): the last point is returned unchanged; earlier points are
// moved by the motion between their time and the scan end.

/**
 * @brief Deskew a LiDAR scan using IMU gyroscope samples, into a caller-owned
 *        buffer.
 *
 * LiDAR points are assumed to be sampled at a constant interval: point i is
 * acquired at `scan.header.timestamp + i * delta_t`. The IMU samples provide
 * the body-frame angular velocity during the scan; they are integrated
 * (zero-order hold) to estimate the sensor orientation at every point's
 * acquisition time. Each point is then rotated into the sensor frame at the
 * scan END (the last point's time, `timestamp + (num_points - 1) * delta_t`),
 * so the last point is returned unchanged and earlier points have their
 * rotational distortion removed. That is the frame of the state the scan is
 * registered with: the IMU is integrated up to the scan end.
 *
 * The samples are filtered to the scan window
 * `[scan_start, scan_start + (num_points - 1) * delta_t]`: samples outside are
 * ignored. Samples are sorted internally, so the input order does not matter.
 * The number of samples that fit the window and the time spent deskewing are
 * logged when a logger is provided.
 *
 * Only rotation is compensated here: the translation the sensor made over the
 * scan (v * (t_end - t_i), about 50 mm for the first point at 1 m/s) is left in
 * the points. The starting velocity this needs is not a problem (the state
 * has it, and over 48 ms the acceleration adds only about 1 mm per m/s^2); the
 * switch-on path deskewSelected() below applies it.
 *
 * @param scan        Single LiDAR scan. `header.timestamp` is the acquisition
 *                    time of `points[0]`, in nanoseconds.
 * @param imu_samples Candidate IMU measurements; those inside the scan window
 *                    are used.
 * @param delta_t     Constant time between consecutive LiDAR points, in
 *                    seconds.
 * @param logger      Logger for the timing / sample-count diagnostics; may be
 *                    null.
 * @param out         Receives the deskewed points, in the scan-end frame and
 *                    with their intensities (resized to the scan size, its
 *                    capacity is reused). Left untouched when the function
 *                    returns false.
 * @return true if @p out holds the deskewed points (an empty scan yields an
 *         empty @p out); false if no IMU sample fell inside the scan window,
 *         in which case the scan is to be used undistorted as it is.
 *
 * @throws std::invalid_argument if @p delta_t is not finite and positive, also
 *         for an empty scan.
 */
bool deskewInto(const Scan &scan,
                const std::vector<msensor::IMUData> &imu_samples,
                double delta_t, const std::shared_ptr<spdlog::logger> &logger,
                PointCloud &out);

// ---------------------------------------------------------------------------
// Rotation and translation deskew (preprocessor.deskew_translation)
//
// Free functions, usable outside the Preprocessor (an offline tool can call
// them with a velocity taken from a trajectory). Times are integer nanosecond
// offsets from the scan's first point, never doubles of epoch nanoseconds.

/// The motion of the sensor over a scan that the IMU samples alone do not give.
struct DeskewMotion {
  /// Subtracted from every gyro sample (rad/s), in the total rotation and in
  /// the sweep.
  Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
  /// Velocity of the sensor at the scan end (the last point), in m/s and
  /// expressed in the sensor frame at that time.
  Eigen::Vector3d velocity_end_body = Eigen::Vector3d::Zero();
  /// false: rotation only (the velocity is not known; @c velocity_end_body is
  /// ignored).
  bool translate = false;
};

/// The largest speed a deskew translates by (m/s). Faster than any sensor
/// carrier; a velocity above it is an estimate gone wrong, and shearing the
/// scan by it would be worse than not translating.
inline constexpr double kMaxDeskewSpeed = 20.0;

/// Scales @p motion.velocity_end_body down to kMaxDeskewSpeed if it is faster
/// (a motion that does not translate is left alone). Returns true if it did.
bool limitDeskewSpeed(DeskewMotion &motion);

/// What a run compensates in a scan.
enum class DeskewMode { Off, RotationOnly, Translation };

/// The token of @p mode in a `# deskew = ` header line of a TUM file and in a
/// map's provenance: a file format.
constexpr std::string_view toString(DeskewMode mode) {
  switch (mode) {
  case DeskewMode::Translation:
    return "translation";
  case DeskewMode::RotationOnly:
    return "rotation-only";
  case DeskewMode::Off:
    break;
  }
  return "off";
}

/// The mode toString() names @p token, or nullopt.
constexpr std::optional<DeskewMode> parseDeskewMode(std::string_view token) {
  for (const DeskewMode mode :
       {DeskewMode::Off, DeskewMode::RotationOnly, DeskewMode::Translation}) {
    if (toString(mode) == token) {
      return mode;
    }
  }
  return std::nullopt;
}

/// The mode of a run that deskews the points (@p deskewed: the rotation at
/// least) and was asked to remove the @p translation too, which needs the
/// former.
constexpr DeskewMode deskewModeFor(bool deskewed, bool translation) {
  if (!deskewed) {
    return DeskewMode::Off;
  }
  return translation ? DeskewMode::Translation : DeskewMode::RotationOnly;
}

/// Selects the points of a RAW scan that are worth deskewing and filtering:
/// the indices (ascending) of those that are not an exact (0, 0, 0), which is
/// what the driver writes for a miss, and, when @p min_distance >= 0, that pass
/// `!(|p|^2 < min_distance^2)` on the raw point (float arithmetic like
/// VoxelFilter's range test; NaN points fail). Translating a miss would put a
/// ghost point in the scan, and the range of a translated point is not the
/// sensor's.
/// @param indices Replaced by the result; its capacity is reused.
void selectRawPoints(const PointCloud &points, float min_distance,
                     std::vector<std::uint32_t> &indices);

/**
 * @brief Deskews the points @p indices of @p scan into the sensor frame at the
 *        scan end, removing the rotation and, if @p motion.translate, the
 *        translation of the sensor over the scan.
 *
 * Point i is expressed as `q_i = R_end^T R_i p_i - v_end * tau_i`, with
 * `tau_i = (t_end - t_i)` and `v_end` the velocity at the scan end in the
 * sensor frame of that time (the second term is dropped when not translating).
 * A point exactly at (0, 0, 0), a miss, stays there.
 *
 * Time: `t_i = pointOffsetNs(i)` (ScanTiming.hh), `t_end = pointOffsetNs(N -
 * 1)` with N the size of the scan (not of @p indices). The IMU samples with
 * offset in
 * `[0, t_end]` (their stamp minus the scan's, as a signed difference) are used,
 * sorted; the others are ignored. The gyro is `sample - motion.gyro_bias`. Each
 * sample is held forward over its interval, the first one backward to the scan
 * start and the last one forward to `t_end`, like deskewInto().
 *
 * @param indices Ascending indices of the points to deskew (see
 *        selectRawPoints()), each less than the scan size.
 * @param out One deskewed point per index, in that order, with the intensity of
 *        the input point (resized, capacity reused). Left untouched when the
 *        function returns false.
 * @return false if no IMU sample falls inside the window: the caller then uses
 *         the points as they are. An empty scan or an empty selection returns
 *         true with an empty @p out.
 * @throws std::invalid_argument if @p points_per_second is 0 or @p indices are
 *         not ascending, std::out_of_range if one is past the scan.
 */
bool deskewSelected(const Scan &scan, std::span<const std::uint32_t> indices,
                    std::span<const msensor::IMUData> imu_samples,
                    unsigned int points_per_second, const DeskewMotion &motion,
                    PointCloud &out);

} // namespace mslam
