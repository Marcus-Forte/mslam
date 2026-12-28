#pragma once

#include "mslam/common/Points.hh"
#include "mslam/map/IMap.hh"
#include "mslam/map/VoxelHashMap.hh"

#include <array>
#include <cstddef>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace mslam {

/// The coarse companion map of a LocalizationMap: the same points at a larger
/// voxel, for the global part of an initial alignment (InitialAligner). The
/// defaults are the config's `localization.init_coarse_*` (0.25 m voxels, 8
/// points per voxel; the radius follows from `init_coarse_gate`, see
/// searchRadiusForGate()).
struct CoarseMapParameters {
  float voxel_size = 0.25F;
  std::size_t max_points_per_voxel = 8;
  int search_radius = 4; ///< voxels, [0, VoxelHashMap::kMaxAdjacentVoxels]
};

/// How the voxel map of a LocalizationMap is built: the config's
/// `map.resolution`, `map.max_points_per_voxel` and `map.search_radius`, and
/// optionally the coarse companion map.
struct LocalizationMapParameters {
  float voxel_size = 0.2F;
  std::size_t max_points_per_voxel = 5;
  int search_radius = 1; ///< voxels, [0, VoxelHashMap::kMaxAdjacentVoxels]
  /// When set, a second VoxelHashMap is filled from the same clouds, in the
  /// same order and with the same `addScan` rule (the first N points of a
  /// voxel stay), in the same pass: each input cloud goes into both maps
  /// before it is released. Not the centroids of the frozen points: the first
  /// N points per voxel in input order are what Step 0a measured.
  std::optional<CoarseMapParameters> coarse;
};

/**
 * @brief A map that is only read: a VoxelHashMap filled once and frozen.
 *
 * Built from a list of clouds, in list order and then point order, with the
 * same insertion rule as the registration map (`addScan`: the first
 * `max_points_per_voxel` points of a voxel stay), so the result equals one
 * addScan() of the concatenated clouds. The map is frozen at the end of the
 * build: nothing can write to it, and its content version never changes while
 * it is frozen.
 *
 * Two builds, because the two uses differ:
 * - forStartup(): the points of a map file. What addScan() kept is also stored
 *   as publishable chunks (at most kMaxChunkPoints each, in insertion order),
 *   and the input clouds are released once the map is built.
 * - forSwitch(): the clouds a session already published, at a switch from
 *   mapping to localization. Nothing is published (the viewers have it) and
 *   no reference to the input is kept, so the session's clouds are freed
 *   when their owners drop them.
 *
 * With `LocalizationMapParameters::coarse` the build also fills a coarse
 * VoxelHashMap (frozen too), read through coarseMap().
 *
 * releaseForMapping() hands the VoxelHashMap back, unfrozen, for a switch to
 * mapping and drops the coarse map; the LocalizationMap is empty after it.
 *
 * Thread safety: the readers of the map are safe for concurrent use (IMap's
 * contract). The LocalizationMap object itself is not synchronized; call
 * releaseForMapping() from the thread that owns it.
 */
class LocalizationMap {
public:
  /// Largest number of points in one published chunk (`StreamMap`'s default
  /// chunk).
  static constexpr std::size_t kMaxChunkPoints = 65536;

  struct Statistics {
    std::size_t points_read = 0; ///< points of all the input clouds
    std::size_t points_kept = 0; ///< points the map holds
    std::size_t voxels = 0;
    /// Axis-aligned box of the kept points (min, max); zeros when none.
    std::array<float, 3> bounds_min{};
    std::array<float, 3> bounds_max{};
    std::size_t pool_bytes = 0;  ///< VoxelHashMap's point pool
    std::size_t table_bytes = 0; ///< its hash table (an estimate)
    std::size_t chunk_bytes = 0; ///< the published chunks; 0 for forSwitch()
    /// The coarse map (all 0 without one, and after releaseForMapping(),
    /// which drops it).
    std::size_t coarse_points = 0; ///< points the coarse map holds
    std::size_t coarse_voxels = 0;
    std::size_t coarse_pool_bytes = 0;
    std::size_t coarse_table_bytes = 0;
  };

  /// The start-up build (see the class comment). Null clouds are skipped.
  /// @p normals is empty, or has one surface normal per point of the clouds, in
  /// order (zero: none); the map keeps those of the points it keeps. The coarse
  /// map gets none.
  /// \throws std::invalid_argument if no point is kept, @p normals has another
  ///         size, or the parameters are not valid (voxel size not finite and >
  ///         0, no points per voxel, search radius outside [0,
  ///         VoxelHashMap::kMaxAdjacentVoxels]).
  static LocalizationMap
  forStartup(std::vector<std::shared_ptr<const PointCloud>> clouds,
             const LocalizationMapParameters &parameters,
             std::vector<Eigen::Vector3f> normals = {});

  /// The build at a mapping-to-localization switch (see the class comment).
  /// Same errors as forStartup().
  static LocalizationMap
  forSwitch(std::vector<std::shared_ptr<const PointCloud>> clouds,
            const LocalizationMapParameters &parameters);

  LocalizationMap(LocalizationMap &&) noexcept = default;
  LocalizationMap &operator=(LocalizationMap &&) noexcept = default;
  LocalizationMap(const LocalizationMap &) = delete;
  LocalizationMap &operator=(const LocalizationMap &) = delete;

  /// False after releaseForMapping().
  bool holdsMap() const { return map_ != nullptr; }

  /// The frozen map, for reading.
  /// \throws std::logic_error after releaseForMapping().
  const IMap &map() const;
  /// The same map as a shared pointer to a const object, for a reader that
  /// keeps it (registrations). \throws std::logic_error after
  /// releaseForMapping().
  std::shared_ptr<const VoxelHashMap> sharedMap() const;

  /// The frozen map as the `IMap` a `Slam` registers against: the same object
  /// as map(), for the one Slam that tracks in it (SlamPipeline checks the
  /// identity). It is frozen, so a stray write through it throws
  /// std::logic_error instead of changing the map.
  /// \throws std::logic_error after releaseForMapping().
  std::shared_ptr<IMap> registrationMap() const;

  /// Whether a coarse map was built and is still held.
  bool hasCoarseMap() const { return coarse_map_ != nullptr; }
  /// The frozen coarse map, for reading. Its search radius is the one of
  /// CoarseMapParameters.
  /// \throws std::logic_error when there is none (not requested, or released
  ///         by releaseForMapping()).
  const VoxelHashMap &coarseMap() const;

  /// The kept points as chunks of at most kMaxChunkPoints, in insertion
  /// order; empty for forSwitch() and after releaseForMapping().
  const std::vector<std::shared_ptr<const PointCloud>> &chunks() const {
    return chunks_;
  }

  /// The numbers of the build. After releaseForMapping() the sizes are those
  /// at release time (the map is no longer measured).
  const Statistics &statistics() const { return statistics_; }

  /// Unfreezes the VoxelHashMap and returns it, with its content and content
  /// version unchanged, for a pipeline that goes on mapping into it. The
  /// LocalizationMap holds no map afterwards (holdsMap() is false, map() and
  /// sharedMap() throw) and no chunks or coarse map.
  /// \throws std::logic_error if called twice.
  std::shared_ptr<VoxelHashMap> releaseForMapping();

private:
  LocalizationMap() = default;
  static LocalizationMap
  build(std::vector<std::shared_ptr<const PointCloud>> clouds,
        const LocalizationMapParameters &parameters, bool publish,
        std::span<const Eigen::Vector3f> normals);
  /// map_. \throws std::logic_error naming @p method when it was released.
  const std::shared_ptr<VoxelHashMap> &heldMap(const char *method) const;

  std::shared_ptr<VoxelHashMap> map_;
  std::shared_ptr<VoxelHashMap> coarse_map_;
  std::vector<std::shared_ptr<const PointCloud>> chunks_;
  Statistics statistics_;
};

} // namespace mslam
