#pragma once

#include "mslam/common/Points.hh"

#include "msensor/interface/IImu.hh"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iosfwd>
#include <span>
#include <string>
#include <vector>

namespace mslam {

PointCloud readPlyPointCloud(const std::filesystem::path &path);

/// A PLY file's points and its header's `comment` lines (the text after
/// `comment `, in file order, without the line end).
struct PlyPointCloudFile {
  PointCloud cloud;
  std::vector<std::string> comments;
};

/// readPlyPointCloud() that also returns the header comments (the provenance
/// lines of `mapProvenanceComments()` among them).
PlyPointCloudFile
readPlyPointCloudWithComments(const std::filesystem::path &path);

/// Reads a `.pbscan` recording as one cloud: the points of every LiDAR scan
/// entry, appended in file order (IMU entries are skipped, nothing is deskewed
/// or transformed). Meaningful for a static recording. Throws
/// std::runtime_error if the file cannot be read.
PointCloud readPbscanPointCloud(const std::filesystem::path &path);

/// Reads the first @p num_scans LiDAR scans of a `.pbscan` recording as one
/// cloud and stops reading the file after them (so it is fast on a long
/// recording). Unlike readPbscanPointCloud() it drops the driver's misses
/// (points exactly at (0,0,0)) and, when @p min_distance >= 0, every point
/// closer than that to the sensor origin, as the preprocessing of the mapping
/// session does with `preprocessor.min_distance_to_center`: a point is kept if
/// `|p|^2 >= min_distance^2` in float arithmetic (a NaN point is dropped). A
/// negative @p min_distance only drops the misses. Nothing is deskewed or
/// transformed. @p num_scans larger than the recording reads all of it.
/// Throws std::runtime_error if the file cannot be read.
PointCloud readPbscanFirstScans(const std::filesystem::path &path,
                                std::size_t num_scans, float min_distance);

/// Reads @p path as `.ply` (readPlyPointCloud) or `.pbscan`
/// (readPbscanPointCloud), chosen by the extension (case-sensitive).
/// \throws std::runtime_error for any other extension.
PointCloud readPointCloud(const std::filesystem::path &path);

/// Replays a `.pbscan` recording in file order: every IMU entry goes to
/// @p on_imu and every LiDAR scan entry to @p on_scan (moved; the callback may
/// keep it). Throws std::runtime_error if the file cannot be read.
void replayRecording(
    const std::filesystem::path &path,
    const std::function<void(const msensor::IMUData &)> &on_imu,
    const std::function<void(Scan &&)> &on_scan);

/// Size in bytes of the binary PLY `writePlyPointCloud` writes for
/// `num_points` points and the given header @p comments (each costs
/// `comment ` + its text + a line end). Throws std::invalid_argument for a
/// comment the writers refuse.
std::uintmax_t plyFileSize(std::size_t num_points,
                           std::span<const std::string> comments = {});

/// Writes the concatenation of `chunks` as a binary little-endian PLY
/// (`property float x y z intensity`, the layout three.js' PLYLoader in
/// `viewer/` reads). The chunks are written in place, without being joined.
/// Each of @p comments becomes a `comment <text>` header line, after the
/// format line; the readers that skip unknown header keywords (the viewer,
/// readPlyPointCloud()) ignore them. A comment must not contain a line end.
/// Returns the number of bytes written; throws std::runtime_error if the
/// stream fails and std::invalid_argument for a comment with a newline
/// (nothing is written then).
std::uintmax_t writePlyPointCloud(std::ostream &out,
                                  std::span<const PointCloud> chunks,
                                  std::span<const std::string> comments = {});

/// Writes `cloud` to `path` (overwriting), with the header @p comments as
/// above. Throws std::runtime_error if the file cannot be opened or written,
/// std::invalid_argument for a comment with a newline (no file is created).
std::uintmax_t writePlyPointCloud(const std::filesystem::path &path,
                                  const PointCloud &cloud,
                                  std::span<const std::string> comments = {});

/**
 * @brief Writes a binary PLY of unknown length without holding it in memory.
 *
 * The layout is that of writePlyPointCloud() (little-endian floats
 * `x y z intensity`), but the vertex count is only known at the end: the
 * header is written with a fixed-width placeholder, `element vertex <count>`
 * padded with trailing spaces to `kCountWidth` characters, and finish() seeks
 * back and writes the real count in the same place. Trailing blanks are
 * ignored by every PLY reader that splits header lines on whitespace
 * (PLYLoader, `viewer/`, readPlyPointCloud()), where leading zeros could be
 * taken for an octal number by a C reader.
 *
 * The file is complete only after finish(); until then its count is 0. Not
 * copyable. Not thread-safe.
 */
class PlyPointCloudWriter {
public:
  /// Characters of the count field in the header.
  static constexpr std::size_t kCountWidth = 10;
  /// Largest number of points the field holds (10 digits, 160 GB of points).
  static constexpr std::uint64_t kMaxPoints = 9'999'999'999ULL;

  /// Opens @p path (truncating) and writes the header, with @p comments as
  /// `comment <text>` lines before the vertex element (see
  /// writePlyPointCloud()).
  /// \throws std::runtime_error if the file cannot be opened or written.
  /// \throws std::invalid_argument for a comment with a newline (no file is
  ///         created).
  explicit PlyPointCloudWriter(const std::filesystem::path &path,
                               std::span<const std::string> comments = {});

  /// Appends @p points. \throws std::runtime_error if the stream fails, if
  /// the count would exceed kMaxPoints, or after finish().
  void write(std::span<const Point> points);

  /// Writes the final count and closes the file; returns its size in bytes.
  /// \throws std::runtime_error if the stream fails, or if called twice.
  std::uintmax_t finish();

  std::uint64_t pointCount() const { return count_; }
  const std::filesystem::path &path() const { return path_; }

private:
  std::filesystem::path path_;
  std::ofstream out_;
  std::uint64_t count_ = 0;
  std::uintmax_t count_offset_ = 0; ///< where the count field starts
  std::uintmax_t header_size_ = 0;
  bool finished_ = false;
};

} // namespace mslam
