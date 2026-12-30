#pragma once

// PLY files (library slam_io): the reader and the two writers.

#include "mslam/common/Points.hh"

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iosfwd>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace mslam {

/// The points of an ascii or binary PLY file: the `vertex` element's x, y, z
/// and `intensity` (0 without one). Other properties and elements are skipped.
/// \throws std::runtime_error if the file cannot be opened or is not such a
/// PLY.
PointCloud readPlyPointCloud(const std::filesystem::path &path);

/// A PLY file's points and its header's `comment` lines (the text after
/// `comment `, in file order, without the line end).
struct PlyPointCloudFile {
  PointCloud cloud;
  std::vector<std::string> comments;
  /// One per point, empty unless the vertex element has nx, ny and nz.
  std::vector<Eigen::Vector3f> normals;
};

/// readPlyPointCloud() that also returns the header comments (the provenance
/// lines of `mapProvenanceComments()` among them).
PlyPointCloudFile
readPlyPointCloudWithComments(const std::filesystem::path &path);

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
/// The same file for shared clouds; a null one adds nothing. With @p normals
/// (one per point of the chunks, in order) the vertices also have
/// `property float nx ny nz`. Another count throws std::invalid_argument
/// (nothing is written then).
std::uintmax_t
writePlyPointCloud(std::ostream &out,
                   std::span<const std::shared_ptr<const PointCloud>> chunks,
                   std::span<const std::string> comments = {},
                   std::span<const Eigen::Vector3f> normals = {});

/// Writes `cloud` to `path` (overwriting), with the header @p comments as
/// above. Throws std::runtime_error if the file cannot be opened or written,
/// std::invalid_argument for a comment with a newline (no file is created).
std::uintmax_t writePlyPointCloud(const std::filesystem::path &path,
                                  const PointCloud &cloud,
                                  std::span<const std::string> comments = {});

/// Whether the points of a PlyPointCloudWriter have a colour.
enum class PlyColors { None, PerPoint };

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
 * With PlyColors::PerPoint each row also has `property uchar red green blue`
 * after the floats.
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
                               std::span<const std::string> comments = {},
                               PlyColors colors = PlyColors::None);

  /// Appends @p points. \throws std::runtime_error if the stream fails, if
  /// the count would exceed kMaxPoints, or after finish().
  /// \throws std::invalid_argument unless there is one of @p colors for each
  /// point with PlyColors::PerPoint, and none without.
  void write(std::span<const Point> points, std::span<const Rgb> colors = {});

  /// Writes the final count and closes the file; returns its size in bytes.
  /// \throws std::runtime_error if the stream fails, or if called twice.
  std::uintmax_t finish();

  std::uint64_t pointCount() const { return count_; }
  const std::filesystem::path &path() const { return path_; }

private:
  std::filesystem::path path_;
  PlyColors colors_;
  std::ofstream out_;
  std::vector<char> rows_; ///< the rows of one write() with colours
  std::uint64_t count_ = 0;
  std::uintmax_t count_offset_ = 0; ///< where the count field starts
  std::uintmax_t header_size_ = 0;
  bool finished_ = false;
};

} // namespace mslam
