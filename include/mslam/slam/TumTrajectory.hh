#pragma once

#include "mslam/config/Configuration.hh"
#include "mslam/slam/RunGraph.hh"
#include "mslam/slam/ScanTrajectory.hh"

#include <cstddef>
#include <filesystem>
#include <istream>
#include <optional>
#include <ostream>
#include <span>
#include <string>
#include <vector>

namespace mslam {

class SlamPipeline;

/// Why a run cannot be exported as a TUM trajectory, or nullopt when it can:
/// without `points_per_second` the stamp would be the first point's time, not
/// the scan's last point; with the LiDAR off no scan is registered.
std::optional<std::string> tumExportRefusal(const SlamConfiguration &config);

/// What the `#` header lines of a TUM file say about how it was made. Add a
/// field and a line in tumHeaderLines() when a convention changes.
struct TumExportInfo {
  SlamStrategy strategy = SlamStrategy::Odometry;
  SlamMode mode = SlamMode::Mapping; ///< the start mode
  std::string localization_map;      ///< the frozen map's path (Localization)
  /// FNV-1a 64 of the map file's bytes, lower-case hex, 16 digits; empty when
  /// not known. Not cryptographic: it tells which file a trajectory was made
  /// against.
  std::string localization_map_hash;
  /// The stretches of the run in each mode, in order (the first is the start
  /// mode) with the stamp of each one's first scan. Written as a `# modes =`
  /// line only when there is more than one, so a run without a switch has the
  /// header it always had.
  std::vector<ModeSegment> mode_segments;
  unsigned int points_per_second = 0;
  std::string config_path; ///< empty: not known
  bool deskew = false;
  bool deskew_translation = false; ///< preprocessor.deskew_translation
  bool with_imu = false;
  /// The config's `imu_extrinsic`. Written as an `# imu extrinsic =` line only
  /// when set (and the IMU is on), so a run without one has the header it
  /// always had.
  std::optional<ImuExtrinsic> imu_extrinsic;
  std::size_t seed_rows = 0;
  std::size_t keyframes = 0;  ///< pose graph only
  std::size_t loop_edges = 0; ///< pose graph only
  std::size_t scans_deskew_without_imu = 0;
  // Preprocessor::Stats of the translation path (printed with it only).
  std::size_t scans_translated = 0;
  std::size_t scans_rotation_only = 0;
  std::size_t velocity_clamps = 0;
  std::size_t points_selected = 0;
  std::size_t points_deskewed = 0;
};

/// @p config with the start mode and the loaded map the pipeline has now: a
/// Reset turns a localization run into a mapping run that no longer has the
/// map. What the headers of a run's files are made from.
SlamConfiguration startConfiguration(SlamConfiguration config,
                                     const SlamPipeline &pipeline);

/// The header of a finished run: startConfiguration() of @p config, the
/// pipeline's records, back-end result and preprocessing counters.
TumExportInfo describeTumExport(const SlamConfiguration &config,
                                std::string config_path,
                                const SlamPipeline &pipeline);
/// The same, with the counts of @p graph in place of the pipeline's runGraph():
/// for a header of a run that is still going on.
TumExportInfo describeTumExport(const SlamConfiguration &config,
                                std::string config_path,
                                const SlamPipeline &pipeline,
                                const RunGraph &graph);

/// The `# ...` lines (without the line break) for @p info, in file order. The
/// line `# deskew = <mode>: ...` starts with a stable token that tools read:
/// `translation` (rotation and translation, the pose is the sensor's at the
/// stamp), `rotation-only` (the translation of each pose lags its rotation by
/// about half a scan) or `off` (each pose is an average over the scan).
std::vector<std::string> tumHeaderLines(const TumExportInfo &info);

/// The `x y z qx qy qz qw` of a row, @p separator between them: 9 decimals,
/// the quaternion normalised with qw >= 0.
std::string formatTumPose(const Eigen::Affine3d &pose, char separator);

/// Writes the header lines and one row `t x y z qx qy qz qw` per pose: exactly
/// 8 columns, `t` in seconds formatted from the integer nanoseconds (never a
/// double), 9 decimals everywhere, the quaternion normalised with qw >= 0. If
/// some stamp is not greater than the one before, the file is still written but
/// a header line says how many (readTumTrajectory() refuses it).
/// \throws std::invalid_argument for a negative stamp.
void writeTumTrajectory(std::ostream &out, const TumExportInfo &info,
                        std::span<const StampedPose> poses);

/// Reads a TUM file: blank lines and `#` lines are skipped; every other line
/// must have 8 finite numbers `t x y z qx qy qz qw`, with t as
/// `<seconds>[.<fraction>]` parsed to integer nanoseconds exactly (digits
/// beyond the ninth fractional one round), strictly increasing, and a
/// quaternion whose norm is within 1e-3 of 1 (it is normalised).
/// @param source Names the input in error messages (`source:line: ...`).
/// \throws std::runtime_error
std::vector<StampedPose> readTumTrajectory(std::istream &in,
                                           const std::string &source);

/// readTumTrajectory() of a file. \throws std::runtime_error if it cannot be
/// opened.
std::vector<StampedPose> loadTumTrajectory(const std::filesystem::path &path);

} // namespace mslam
