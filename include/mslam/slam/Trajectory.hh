#pragma once

// A trajectory read back from a file, the CSV of bench_slam or a TUM file, as
// the offline tools use it (library slam).

#include "mslam/slam/Deskew.hh"

#include <Eigen/Geometry>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <istream>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace mslam {

/// One pose of a trajectory file, in the map frame: the pose of the scan-end
/// frame of one scan. What `timestamp_ns` is the time of depends on the file
/// (Trajectory::stamp()).
struct TrajectoryRow {
  std::uint64_t timestamp_ns = 0;
  double x = 0.0, y = 0.0, z = 0.0;          ///< m
  double roll = 0.0, pitch = 0.0, yaw = 0.0; ///< rad, R = Rx * Ry * Rz
  /// Set by the TUM reader: the rotation exactly as the quaternion gave it. The
  /// Euler angles are then unused (and 0), so no angle singularity or rounding
  /// comes in.
  std::optional<Eigen::Matrix3d> rotation;

  /// The rotation matrix if set, otherwise `toAffine(x, y, z, roll, pitch,
  /// yaw)`.
  Eigen::Affine3d pose() const;
};

/// What a row's timestamp is the time of.
enum class TrajectoryStamp {
  ScanStart, ///< the scan's header (first point), as `bench_slam --trajectory`
  ScanEnd,   ///< the scan's last point, as the TUM file of `bench_slam --tum`
};

/// The rows of a trajectory file, one representation for both formats. Row
/// order is the file order.
class Trajectory {
public:
  /// Adds a row; returns false (and adds nothing) if a row with the same
  /// timestamp exists.
  bool add(const TrajectoryRow &row);

  std::size_t size() const { return rows_.size(); }
  const TrajectoryRow &row(std::size_t index) const { return rows_[index]; }
  /// Index of the row with exactly this timestamp.
  std::optional<std::size_t> find(std::uint64_t timestamp_ns) const;
  /// Index of the row nearest to @p timestamp_ns that is within @p max_diff_ns
  /// of it (either side) and has `used[index] == 0`; the earlier row on a tie.
  /// @param used one flag per row (a shorter span counts the rest as unused).
  std::optional<std::size_t> findNearest(std::uint64_t timestamp_ns,
                                         std::uint64_t max_diff_ns,
                                         std::span<const char> used) const;
  /// The pose at any time from the two rows around it: the translation linear,
  /// the rotation slerped. nullopt before the first row, after the last one,
  /// and between two rows more than @p max_gap_ns apart. The time is that of
  /// the poses only with TrajectoryStamp::ScanEnd.
  std::optional<Eigen::Affine3d> poseAt(std::uint64_t timestamp_ns,
                                        std::uint64_t max_gap_ns) const;

  TrajectoryStamp stamp() const { return stamp_; }
  void setStamp(TrajectoryStamp stamp) { stamp_ = stamp; }

  /// The deskew mode the producer wrote in the header of the file (the token
  /// after `# deskew = `, see tumHeaderLines()), or nullopt when the file does
  /// not say (the CSV, or a TUM file of another tool) or names an unknown one.
  std::optional<DeskewMode> deskewMode() const { return deskew_mode_; }
  void setDeskewMode(std::optional<DeskewMode> mode) { deskew_mode_ = mode; }

private:
  std::vector<TrajectoryRow> rows_;
  std::map<std::uint64_t, std::size_t> index_;
  TrajectoryStamp stamp_ = TrajectoryStamp::ScanStart;
  std::optional<DeskewMode> deskew_mode_;
};

/// Parses the CSV `bench_slam --trajectory` writes, or any producer of the
/// same columns. The first line is the header; the columns `timestamp_ns, x, y,
/// z, roll, pitch, yaw` are found by name and any other column is ignored (so
/// are blank lines). \p source names the input in error messages. The stamps
/// are those of the scans' first points (TrajectoryStamp::ScanStart).
/// \throws std::runtime_error naming the line for a missing column, a missing
///         or malformed (or non-finite) number, or a repeated timestamp.
Trajectory parseTrajectoryCsv(std::istream &input, const std::string &source);

/// parseTrajectoryCsv() of a file. \throws std::runtime_error if it cannot be
/// opened.
Trajectory loadTrajectoryCsv(const std::filesystem::path &path);

/// Parses a trajectory of either format, told apart by content: when the first
/// non-blank line has a comma and the column name `timestamp_ns` the input is
/// the bench_slam CSV (parseTrajectoryCsv()), otherwise it is TUM
/// (readTumTrajectory(): `t x y z qx qy qz qw`, `#` lines). TUM stamps are the
/// scan ends (TrajectoryStamp::ScanEnd) and the header's
/// `# deskew = <mode>` token, if known, goes to Trajectory::deskewMode().
/// \throws std::runtime_error as the two parsers do.
Trajectory parseTrajectory(std::istream &input, const std::string &source);

/// parseTrajectory() of a file. \throws std::runtime_error if it cannot be
/// opened.
Trajectory loadTrajectory(const std::filesystem::path &path);

/// The warning for a trajectory whose header names another deskew mode than
/// the one a dense cloud is built in (DenseCloudParameters::deskewMode()), or
/// nullopt. The three modes place the poses differently: translation at the
/// scan end, rotation-only with the translation about mid-scan, off as a scan
/// average, so a dense cloud in another mode puts the points off by about the
/// motion over the scan. The message (one line) names both modes, says what
/// goes wrong and gives the dense_cloud option of the trajectory's mode
/// (`--deskew-translation on`, `--deskew-translation off` or `--no-deskew`).
/// A trajectory that does not say (Trajectory::deskewMode() empty) gives none.
std::optional<std::string> trajectoryModeWarning(const Trajectory &trajectory,
                                                 DeskewMode dense_mode);

} // namespace mslam
