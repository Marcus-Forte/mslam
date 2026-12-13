#pragma once

#include "mslam/common/Points.hh"
#include "mslam/map/IMap.hh"
#include "mslam/map/VoxelHashMap.hh"

#include <array>
#include <cstddef>
#include <memory>
#include <vector>

namespace mslam {

/// How the voxel map of a FrozenMap is built: the config's `map.resolution`,
/// `map.max_points_per_voxel` and `map.search_radius`.
struct FrozenMapParameters {
  float voxel_size = 0.2F;
  std::size_t max_points_per_voxel = 5;
  int search_radius = 1; ///< voxels, [0, VoxelHashMap::kMaxAdjacentVoxels]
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
 * releaseForMapping() hands the VoxelHashMap back, unfrozen, for a switch to
 * mapping; the FrozenMap is empty after it.
 *
 * Thread safety: the readers of the map are safe for concurrent use (IMap's
 * contract). The FrozenMap object itself is not synchronized; call
 * releaseForMapping() from the thread that owns it.
 */
class FrozenMap {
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
  };

  /// The start-up build (see the class comment). Null clouds are skipped.
  /// \throws std::invalid_argument if no point is kept, or the parameters are
  ///         not valid (voxel size not finite and > 0, no points per voxel,
  ///         search radius outside [0, VoxelHashMap::kMaxAdjacentVoxels]).
  static FrozenMap
  forStartup(std::vector<std::shared_ptr<const PointCloud>> clouds,
             const FrozenMapParameters &parameters);

  /// The build at a mapping-to-localization switch (see the class comment).
  /// Same errors as forStartup().
  static FrozenMap
  forSwitch(std::vector<std::shared_ptr<const PointCloud>> clouds,
            const FrozenMapParameters &parameters);

  FrozenMap(FrozenMap &&) noexcept = default;
  FrozenMap &operator=(FrozenMap &&) noexcept = default;
  FrozenMap(const FrozenMap &) = delete;
  FrozenMap &operator=(const FrozenMap &) = delete;

  /// False after releaseForMapping().
  bool holdsMap() const { return map_ != nullptr; }

  /// The frozen map, for reading.
  /// \throws std::logic_error after releaseForMapping().
  const IMap &map() const;
  /// The same map as a shared pointer to a const object, for a reader that
  /// keeps it (registrations). \throws std::logic_error after
  /// releaseForMapping().
  std::shared_ptr<const VoxelHashMap> sharedMap() const;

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
  /// FrozenMap holds no map afterwards (holdsMap() is false, map() and
  /// sharedMap() throw) and no chunks.
  /// \throws std::logic_error if called twice.
  std::shared_ptr<VoxelHashMap> releaseForMapping();

private:
  FrozenMap() = default;
  static FrozenMap build(std::vector<std::shared_ptr<const PointCloud>> clouds,
                         const FrozenMapParameters &parameters, bool publish);

  std::shared_ptr<VoxelHashMap> map_;
  std::vector<std::shared_ptr<const PointCloud>> chunks_;
  Statistics statistics_;
};

} // namespace mslam
