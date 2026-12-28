#pragma once

#include "mslam/common/Points.hh"
#include "mslam/config/Configuration.hh"

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace mslam {

/// Provenance of a saved map: what made its points, as `comment` lines of the
/// PLY header (writePlyPointCloud(), PlyPointCloudWriter). A map is only
/// trusted by a localization whose own configuration shapes the scans the same
/// way, so the lines carry the settings that decide which points a map has.
///
/// A line is `mslam <key> = <value>`. Pure functions, no I/O; the file side
/// lives in PlyIO.hh.
///
/// Keys written by mapProvenanceComments():
///   format_version                    1 (kMapProvenanceVersion)
///   strategy                          odometry | pose_graph
///   frame                             map (pose graph, or a localization
///                                     start: the loaded map's frame) | odom
///   map.resolution                    voxel size of the map, m
///   map.max_points_per_voxel
///   map.search_radius                 voxels
///   normals.version                   NormalEstimator::kVersion
///   normals.hash                      mapNormalsHash(), added by
///                                     writeMapFile()
///   preprocessor.voxel_size           input scan voxel size, m
///   preprocessor.downsample_filter    voxel_grid | voxel_hash
///   preprocessor.min_distance_to_center
///   preprocessor.min_intensity
///   preprocessor.points_per_second
///   preprocessor.deskew               true | false
///   preprocessor.deskew_translation   true | false
///   recording                         what was mapped (a path or an address)
///   config                            the configuration file's path
/// (There is no maximum distance in the preprocessor, so none is written.)
/// `dense_cloud` writes its own lines with provenanceLine(): the same
/// `preprocessor.*` keys for what it applied, plus `source`, `trajectory` and
/// its `dense.*` options; they carry no `map.*` keys, so nothing is compared
/// for those.
inline constexpr int kMapProvenanceVersion = 1;

/// One `mslam <key> = <value>` line, as the header stores it (without
/// the `comment ` keyword).
std::string provenanceLine(std::string_view key, std::string_view value);

/// The text a value takes in a provenance line: the shortest decimal that
/// reads back as the same number (0.1F is "0.1").
std::string provenanceFloat(float value);
std::string provenanceInteger(std::uint64_t value);

/// The provenance lines of a map made with @p config. @p recording and
/// @p config_path are free text (empty ones are written as `unknown`).
std::vector<std::string> mapProvenanceComments(const SlamConfiguration &config,
                                               std::string_view recording,
                                               std::string_view config_path);

/// One human-readable line per setting of the map's @p comments (the header
/// comments of a PLY, mslam lines and others) that differs from @p config:
/// map.resolution, map.max_points_per_voxel, preprocessor.voxel_size,
/// downsample_filter, min_distance_to_center, min_intensity, deskew and
/// deskew_translation. A key the comments do not carry is not compared, so a
/// PLY without mslam comments yields nothing; an unknown format version yields
/// one line saying nothing was checked. Numbers match within a relative 1e-6.
std::vector<std::string>
mapProvenanceWarnings(std::span<const std::string> comments,
                      const SlamConfiguration &config);

/// The `normals.hash` of a map file with these points and normals, both in file
/// order: `fnv1a64:` and 16 hex digits over the bytes of all points, then of
/// all normals.
std::string
mapNormalsHash(std::span<const std::shared_ptr<const PointCloud>> chunks,
               std::span<const Eigen::Vector3f> normals);

/// Whether the @p normals a map file holds are the ones this configuration
/// would compute from its points: its @p comments have the known format
/// version, map.resolution, map.max_points_per_voxel, map.search_radius and
/// normals.version as they are here, and the normals.hash of @p chunks and
/// @p normals (so another program changed neither).
bool mapNormalsFit(std::span<const std::string> comments,
                   const SlamConfiguration &config,
                   std::span<const std::shared_ptr<const PointCloud>> chunks,
                   std::span<const Eigen::Vector3f> normals);

} // namespace mslam
