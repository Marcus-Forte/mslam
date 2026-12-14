#pragma once

#include "mslam/common/Points.hh"
#include "mslam/map/IMap.hh"
#include "mslam/utils/Parallel.hh"
#include <Eigen/Dense>
#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <tsl/robin_map.h>
#include <utility>
#include <vector>

namespace mslam {

/// Estimates surface normals for map points using PCA on KNN neighborhoods.
///
/// Results are cached per map point, so the repeated registration rounds of
/// one scan do not recompute them. A normal is a pure function of the map
/// content (and its search radius), the neighbour count and the query point,
/// so the cache stays valid as long as the map's content does: begin() keeps
/// it while the map is the same object with the same IMap::contentVersion()
/// (a frozen map in localization, the candidates of one alignment), and drops
/// it otherwise (in mapping every scan changes the map). reset() always drops
/// it. Which slot a point gets is not observable (callers read normals through
/// the slots estimateAll() returns, in correspondence order), so keeping the
/// cache changes no result bit. The estimator is meant to be a long-lived
/// member of a registration; dropping keeps the allocated capacity.
class NormalEstimator {
public:
  /// Largest supported neighborhood size.
  static constexpr int kMaxNeighbors = 16;

  explicit NormalEstimator(int num_neighbors = 5);

  /// What begin() did with the cache.
  enum class Begin {
    Kept,         ///< same map object and content version: cache kept
    Reset,        ///< another map or version, or no version: cache dropped
    ResetOverCap, ///< same content, but more entries than allowed: dropped
  };

  /// Start a new registration against `map`: drops all cached normals (but not
  /// their storage). `map` must outlive the following estimate() calls. It
  /// records the map's content version for the next begin().
  void reset(const IMap &map);

  /// Starts a registration against `map`, keeping the cache when it is still
  /// valid: `map` is the same object as at the last begin()/reset() and its
  /// contentVersion() has a value equal to the one recorded then. (The pointer
  /// is only compared, never dereferenced, so a map destroyed in between is
  /// safe: versions are never shared by two maps, a new map at the old address
  /// has another one.) A map with no version is never kept. Above
  /// @p max_cached_entries the cache is dropped even then: only here, never in
  /// the middle of a registration, so the cap changes no result either.
  /// `map` must outlive the following estimate() calls.
  Begin begin(const IMap &map, std::size_t max_cached_entries);

  /// Returns the estimated surface normal for the given map point, or
  /// std::nullopt if it has fewer than 3 neighbors or they are degenerate.
  std::optional<Eigen::Vector3d> estimate(const Point &query);

  /// Normals of the map points of all @p correspondences at once: on return
  /// slots[i] identifies the normal of correspondences[i].second, read with
  /// normal(). The same values as estimate() per point. Points not cached yet
  /// are estimated on @p executor (sequentially when it is null); cache
  /// insertion stays sequential and in correspondence order, so neither the
  /// normals nor the slots depend on the thread count. The map must not change
  /// during the call.
  void estimateAll(const Correspondences &correspondences,
                   std::vector<std::uint32_t> &slots,
                   const ParallelExecutor *executor = nullptr);

  /// The normal stored in @p slot (from estimateAll(), valid until reset()).
  const std::optional<Eigen::Vector3d> &normal(std::uint32_t slot) const {
    return normals_[slot];
  }

  /// Normal of the best-fit plane through `neighbors`. Exposed for testing.
  static std::optional<Eigen::Vector3d>
  fromNeighbors(std::span<const IMap::Neighbor> neighbors);

  /// Number of distinct map points currently cached.
  std::size_t cachedCount() const { return cache_.size(); }

  /// An ESTIMATE of the memory the cache holds: the capacity of the normals
  /// (an optional Vector3d each) plus the hash table's buckets (key, slot and
  /// the table's own bookkeeping); the table's real layout is the library's.
  /// Dropping entries does not give the capacity back, so this is the peak so
  /// far, not the live entries.
  std::size_t memoryBytes() const;

private:
  /// The normal at @p query from its neighbourhood in the map. Reads only the
  /// map, so it may run on several threads at once.
  std::optional<Eigen::Vector3d> compute(const Point &query) const;

  // Keyed on the exact bit pattern of the coordinates, so hashing and equality
  // agree (+0.0 and -0.0 are different keys, which only costs a cache miss).
  struct MapPointKey {
    std::uint32_t x, y, z;
    bool operator==(const MapPointKey &) const = default;
  };

  struct MapPointKeyHash {
    std::size_t operator()(const MapPointKey &key) const noexcept {
      std::uint64_t h = (static_cast<std::uint64_t>(key.x) << 32 | key.y) *
                        0x9E3779B97F4A7C15ULL;
      h ^= static_cast<std::uint64_t>(key.z) * 0xC2B2AE3D27D4EB4FULL;
      h ^= h >> 32;
      h *= 0xD6E8FEB86659FD93ULL;
      h ^= h >> 32;
      return static_cast<std::size_t>(h);
    }
  };

  static MapPointKey keyOf(const Point &point);

  const IMap *map_ = nullptr;
  /// contentVersion() of map_ when the cache was last dropped or kept.
  std::optional<std::uint64_t> version_;
  int num_neighbors_;
  /// Map point -> index into normals_. The normals live in a vector, not in
  /// the hash map, so a parallel phase can fill slots allocated beforehand
  /// without touching the hash map.
  tsl::robin_map<MapPointKey, std::uint32_t, MapPointKeyHash> cache_;
  std::vector<std::optional<Eigen::Vector3d>> normals_;
  /// estimateAll() scratch: map points whose slot is still to be filled.
  std::vector<std::pair<Point, std::uint32_t>> pending_;
};

} // namespace mslam
