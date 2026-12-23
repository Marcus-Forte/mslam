#pragma once

#include "mslam/common/Points.hh"
#include "mslam/config/Configuration.hh"
#include "mslam/slam/SlamPipeline.hh"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <spdlog/logger.h>
#include <string>
#include <vector>

namespace mslam {

/// FNV-1a, 64 bit, over @p bytes. A fast fingerprint of a file, NOT a
/// cryptographic hash: it tells which map file a trajectory was made against,
/// it does not resist tampering.
std::uint64_t fnv1a64(std::span<const std::byte> bytes);

/// fnv1a64() of the whole file, as 16 lower-case hex digits.
/// \throws std::runtime_error if the file cannot be read.
std::string fnv1a64HexOfFile(const std::filesystem::path &path);

/// What checkFloorNormal() found.
struct FloorCheck {
  std::size_t planar_voxels = 0;     ///< voxels (0.3 m) with a plane's shape
  std::size_t horizontal_voxels = 0; ///< those whose normal is within 45 deg
                                     ///< of vertical
  double mean_tilt_deg = 0.0; ///< of the horizontal ones' mean normal from +z
  /// Set when the map does not look z-up; only a warning, nothing is refused.
  std::optional<std::string> warning;
};

/**
 * @brief Whether a map looks z-up, from its points alone (a warning only).
 *
 * The cloud is binned in 0.3 m voxels; a voxel with at least 10 points whose
 * covariance has a plane's shape (smallest eigenvalue at most 5 % of the
 * middle one) gives a normal. Of those, the voxels with a normal within 45 deg
 * of the z axis are the near-horizontal surfaces (floors, ceilings, tables);
 * the mean of their normals, folded to +z, is the dominant near-horizontal
 * normal. The check warns when that normal is more than 10 deg from +z (the
 * map is tilted) or when fewer than 5 % of the planar voxels are
 * near-horizontal (no floor to speak of). With fewer than 20 planar voxels it
 * says nothing.
 *
 * What it cannot see: a wall facing +z is a horizontal surface to it, so a map
 * turned by 90 deg about a horizontal axis passes when it has walls facing the
 * old z axis. The mapping frames of mslam are z-up by construction (the
 * accelerometer sets roll and pitch), so this only guards a map from another
 * tool.
 */
FloorCheck checkFloorNormal(const PointCloud &cloud);

/// A map file ready for a localization start.
struct LoadedLocalizationMap {
  /// The map (fine map from `map.*`, coarse map from `localization.init_*`),
  /// the file's path and hash, and the config's hint. Give `start.map.
  /// registrationMap()` to the Slam, then move `start` into the pipeline.
  LocalizationStart start;
  /// The warnings found (and logged): provenance mismatches against the
  /// config, and the floor check's.
  std::vector<std::string> warnings;
  FloorCheck floor;
  std::size_t points_read = 0;
};

/**
 * @brief Reads `config.localization.map` (PLY) and builds the map of a
 * localization start. The one place that does this I/O: `mslam`, `bench_slam`
 * and the tests call it.
 *
 * Logs, at warn level on @p logger, every mapProvenanceWarnings() line against
 * @p config and the floor check's warning, and an info line with the sizes.
 * Builds LocalizationMap::forStartup() with `map.resolution`,
 * `map.max_points_per_voxel` and `map.search_radius`, and the coarse map of
 * coarseMapParameters(InitialAlignerParameters::fromLocalization(...)). The
 * returned `start.hints` hold startHints(config.localization); the aligner is
 * left null (the pipeline builds the real one).
 *
 * Lives in its own library (`slam_loader`): it needs `slam` (the aligner's
 * parameters, the provenance rules) and `slam_io` (the PLY reader), and
 * `slam_io` must not link moptim.
 *
 * \throws std::runtime_error for an empty path, a file that cannot be read or
 *         has no points (the message names the file); std::invalid_argument
 *         for the map parameters LocalizationMap refuses.
 */
LoadedLocalizationMap loadLocalizationMap(const SlamConfiguration &config,
                                          spdlog::logger &logger);

} // namespace mslam
