#pragma once

#include "mslam/common/Points.hh"
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace mslam {

/**
 * @brief A map of points that scans are registered against.
 *
 * Threading contract: getClosestNeighbor() and findClosestNeighbors() (and so
 * getClosestNNeighbors()) must be safe to call from several threads at once
 * while no non-const method runs; the registrations rely on it to search in
 * parallel during an alignment. getPointCloudRepresentation() is excluded: it
 * may rebuild a cached copy, so it must not run concurrently with anything.
 */
class IMap {
public:
  virtual ~IMap() = default;

  /**
   * @brief A neighbor in the map.
   *
   * A neighbor consists of a point in the map and its associated distance
   * metric (squared distance).
   */
  using Neighbor = std::pair<Point, float>;
  /**
   * @brief Add points to the map.
   *
   * @param scan Points to be added to the map.
   * @return PointCloud The subset of points that were actually inserted.
   */
  virtual PointCloud addScan(const PointCloud &scan) = 0;

  /**
   * @brief Return the single closest neighbor to the query point.
   *
   * @param query Query point in map coordinates.
   * @return Neighbor Closest point and its distance metric.
   */
  virtual Neighbor getClosestNeighbor(const Point &query) const = 0;

  /**
   * @brief Find up to `out.size()` closest neighbors of the query point,
   * without allocating.
   *
   * The neighbors are written to the front of `out`, ordered from nearest to
   * farthest according to the same distance metric used by
   * getClosestNeighbor(). The caller owns the storage, so the hot path
   * (surface normal estimation) can reuse a small stack array.
   *
   * @param query Query point in map coordinates.
   * @param out Output buffer; its size is the maximum number of neighbors.
   * @return Number of neighbors written (0 when `out` is empty or no
   * candidates are available). Entries past the returned count are untouched.
   */
  virtual std::size_t findClosestNeighbors(const Point &query,
                                           std::span<Neighbor> out) const = 0;

  /**
   * @brief Return up to the closest N neighbors to the query point.
   *
   * Convenience wrapper around findClosestNeighbors() that allocates the
   * result. Returns an empty vector when N <= 0 or when no candidates are
   * available.
   *
   * @param query Query point in map coordinates.
   * @param N Maximum number of neighbors to return.
   * @return Up to N nearest neighbors ordered by distance.
   */
  std::vector<Neighbor> getClosestNNeighbors(const Point &query, int N) const {
    std::vector<Neighbor> neighbors(N > 0 ? static_cast<std::size_t>(N) : 0);
    neighbors.resize(findClosestNeighbors(query, neighbors));
    return neighbors;
  }

  /**
   * @brief Get a Point Cloud Representation. Copy might be made.
   *
   * @return PointCloud
   */
  virtual const PointCloud &getPointCloudRepresentation() const = 0;

  /**
   * @brief Bound the map around the current pose.
   *
   * Keeps the map size (and therefore nearest-neighbour lookup cost)
   * independent of how long the session has been running. Implementations
   * may ignore values <= 0 to disable a bound.
   *
   * @param center Current pose position in map coordinates.
   * @param max_range Drop entries farther than this from `center` (m,
   *        <= 0 disables).
   * @param max_voxels Hard upper bound on the number of stored voxels,
   *        evicting those farthest from `center` (<= 0 disables).
   */
  virtual void prune(const Point &center, float max_range, size_t max_voxels) {
    (void)center;
    (void)max_range;
    (void)max_voxels;
  }

  /**
   * @brief Remove all points from the map.
   */
  virtual void clear() = 0;

  /**
   * @brief Identifies the content a search answers from.
   *
   * Two calls that return the same value on the same map object (the same
   * pointer, alive in between) saw the same content and search radius, so
   * anything derived from them, such as a surface normal computed for a query
   * point, is still valid. A value is never shared by two maps: take it with
   * the map's address (a cache is keyed on map pointer + version). It changes
   * whenever a search could answer differently: points were inserted, voxels
   * were erased, the map was emptied, the search radius changed. A call that
   * changes nothing, a rebuild of a cached copy (getPointCloudRepresentation())
   * and freezing or unfreezing keep it. The value says nothing about order:
   * compare for equality only.
   *
   * The default, std::nullopt, means "unknown": the content may change
   * without notice, so nothing derived from the map may be reused. That is
   * today's behaviour, and what the maps of the tests return.
   *
   * @return The version, or std::nullopt if the map does not keep one.
   */
  virtual std::optional<std::uint64_t> contentVersion() const {
    return std::nullopt;
  }
};
} // namespace mslam