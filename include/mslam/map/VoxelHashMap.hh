#pragma once

#include "mslam/map/IMap.hh"
#include "mslam/map/Voxel.hh"
#include <Eigen/Dense>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <tsl/robin_map.h>
#include <vector>

namespace mslam {

/**
 * @brief Voxel hash map holding up to `max_points_per_voxel` points per voxel.
 *
 * The points of all voxels live in one contiguous pool; each voxel owns a
 * fixed-size chunk of `max_points_per_voxel` entries, addressed through the
 * hash map. A lookup therefore costs one hash probe plus a read of contiguous
 * memory, without a separate heap block per voxel. Chunks of pruned voxels are
 * recycled.
 *
 * A map can be frozen (freeze()): every method that would change it then
 * throws, so "never written" is enforced rather than promised. The readers keep
 * working and stay safe for concurrent use (IMap's contract).
 */
class VoxelHashMap : public IMap {
public:
  /// Largest supported neighbourhood radius, in voxels (see
  /// setNumAdjacentVoxelSearch()).
  static constexpr int kMaxAdjacentVoxels = 8;

  VoxelHashMap(float voxel_size, size_t max_points_per_voxel);
  /// \throws std::logic_error while frozen.
  PointCloud addScan(const PointCloud &scan) override;
  /// addScan() of points whose normals are known. @p normals is empty, or has
  /// one per point of @p scan, in order (zero: none). The normal of a point its
  /// voxel has no room for is ignored.
  /// \throws std::invalid_argument for any other size (nothing is added).
  /// \throws std::logic_error while frozen.
  PointCloud addScan(const PointCloud &scan,
                     std::span<const Eigen::Vector3f> normals);

  /// Exhaustive search of the voxel neighbourhood, but neighbouring voxels
  /// that cannot contain a closer point than the best found so far are not
  /// looked up. Returns {0,0,0} at the maximum float distance when the
  /// neighbourhood is empty.
  ClosestNeighbor getClosestNeighbor(const Point &query) const override;
  /// Allowed while frozen: it is not a change of the map.
  void storeNormal(PointId id, const Eigen::Vector3f &normal) const override {
    normals_[id] = normal;
  }
  std::size_t findClosestNeighbors(const Point &query,
                                   std::span<Neighbor> out) const override;
  /// The point-copy rebuild it may do is allowed while frozen (it is not a
  /// change of the map, and it does not change the content version).
  const PointCloud &getPointCloudRepresentation() const override;
  /// \throws std::logic_error while frozen.
  void prune(const Point &center, float max_range, size_t max_voxels) override;
  /// \throws std::logic_error while frozen.
  void clear() override;

  /// Whether the voxel that contains @p point holds any point: one hash
  /// lookup, no neighbourhood search. Safe for concurrent readers.
  bool isOccupied(const Point &point) const {
    return map_.find(PointToVoxel(point, inverse_voxel_size_)) != map_.end();
  }

  /// Search radius around the query voxel, in voxels (1 = 27 voxels).
  /// \throws std::logic_error while frozen (even for the current value).
  /// \throws std::invalid_argument if outside [0, kMaxAdjacentVoxels].
  void setNumAdjacentVoxelSearch(int adjacent_voxels);

  /// Makes the map read-only: addScan(), prune(), clear() and
  /// setNumAdjacentVoxelSearch() throw std::logic_error until unfreeze().
  /// Neither call changes the content version. Not safe to call while another
  /// thread uses the map (like every non-const method).
  void freeze() noexcept { frozen_ = true; }
  void unfreeze() noexcept { frozen_ = false; }
  bool isFrozen() const noexcept { return frozen_; }

  /// A value of one process-wide counter, taken at construction and whenever
  /// the content or the search radius really changes: an addScan() that
  /// inserted a point, a prune() that erased a voxel, a clear() of a non-empty
  /// map, a setNumAdjacentVoxelSearch() with a different value. A call that
  /// changes nothing, the point-copy rebuild, freeze() and unfreeze() keep it.
  /// Two maps never share a version. Always set (see IMap::contentVersion()).
  std::optional<std::uint64_t> contentVersion() const override {
    return version_;
  }

  /// What the map holds in memory, for diagnostics.
  struct MemoryStatistics {
    std::size_t voxels = 0;
    /// Bytes of the point pool and of the normals beside it (their capacity:
    /// chunks of pruned voxels waiting for reuse count, the cached point copy
    /// of getPointCloudRepresentation() does not).
    std::size_t pool_bytes = 0;
    /// An ESTIMATE of the hash table: bucket count times the size of a bucket
    /// (the stored key and value plus 4 bytes of the table's own bookkeeping
    /// per bucket); the table's real layout is the library's.
    std::size_t table_bytes = 0;
  };
  MemoryStatistics memoryStatistics() const;

  /// Edge length of a voxel, in metres.
  float voxelSize() const { return voxel_size_; }
  /// Current search radius around the query voxel, in voxels (see
  /// setNumAdjacentVoxelSearch()).
  int numAdjacentVoxelSearch() const { return adjacent_voxels_; }

  /// Number of occupied voxels (used for diagnostics / tests).
  size_t size() const { return map_.size(); }

private:
  struct Bucket {
    std::uint32_t offset; ///< First point of the chunk in `pool_`.
    std::uint32_t count;  ///< Points stored, <= max_points_per_voxel_.
  };

  /// Squared lower bounds, per axis, between the query and each voxel of the
  /// neighbourhood along that axis (index = shift + adjacent_voxels_).
  struct AxisGaps {
    float gap[2 * kMaxAdjacentVoxels + 1][3];
  };
  AxisGaps computeAxisGaps(const Point &query, const Voxel3 &voxel) const;

  /// The walk both neighbour searches take: the query's own voxel first, then
  /// the others in shift order, leaving out a voxel whose lower bound is above
  /// `limit()` (a squared distance, read before each voxel). `visit(shift
  /// index, point)` is called for every point of the voxels looked up.
  template <class Limit, class Visit>
  void searchNeighborhood(const Point &query, Limit limit, Visit visit) const;

  std::uint32_t allocateChunk();
  /// \throws std::logic_error naming @p method while the map is frozen.
  void requireWritable(const char *method) const;
  void releaseChunk(std::uint32_t offset) { free_chunks_.push_back(offset); }

  float voxel_size_;
  float inverse_voxel_size_;
  size_t max_points_per_voxel_;
  int adjacent_voxels_;
  bool frozen_ = false;
  std::uint64_t version_;
  std::vector<Voxel3> voxel_shifts_;
  size_t home_shift_index_ = 0;

  // tsl::robin_map is faster than std::unordered_map.
  tsl::robin_map<Voxel3, Bucket> map_;
  std::vector<Point> pool_;
  /// The normal of each point of pool_, same size and index; zero: none.
  mutable std::vector<Eigen::Vector3f> normals_;
  std::vector<std::uint32_t> free_chunks_;
  mutable PointCloud map_rep_;
  mutable bool map_rep_dirty_ = true;
  // Scratch buffer reused by prune() to avoid allocation while evicting.
  std::vector<float> prune_distances_;
};

/// The search radius, in voxels, that makes a voxel map of a given resolution
/// answer a nearest-neighbour query out to a gate.
struct SearchRadius {
  int voxels = 1;
  bool clamped = false; ///< The wanted radius was outside the range.
  double wanted = 1.0;  ///< Before clamping.
};

/// `ceil(gate / resolution)` clamped to [1, VoxelHashMap::kMaxAdjacentVoxels].
/// A tolerance of 1e-6 keeps a quotient such as 0.3 / 0.1 (3.0000000000000004,
/// or 3.00000004 from floats) from costing an extra ring of voxels.
SearchRadius searchRadiusForGate(double gate_m, double resolution_m);

} // namespace mslam
