#pragma once

#include "mslam/common/Points.hh"
#include "mslam/map/IMap.hh"
#include "mslam/slam/ICorrespondenceFinder.hh"
#include "mslam/utils/Parallel.hh"
#include <Eigen/Dense>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace mslam {

/// Estimates surface normals for map points using PCA on KNN neighborhoods.
///
/// The map keeps them (IMap::storeNormal()): a normal is computed when a scan
/// first matches its map point, from the neighbours the point has then, and is
/// never computed again while the point is in the map. With fewer than
/// kNeighbors in reach it is used but not stored, so the next use computes it
/// again. The estimator only holds scratch buffers.
class NormalEstimator {
public:
  static constexpr std::size_t kNeighbors = 5;
  /// The rule of estimate(), written into map files. Raise it when estimate()
  /// gives another normal for the same points: saved normals of the older rule
  /// are then not used.
  static constexpr int kVersion = 1;

  struct Estimate {
    Eigen::Vector3f normal = Eigen::Vector3f::Zero(); ///< zero: no plane
    bool complete =
        false; ///< from kNeighbors neighbours, so the map may keep it
  };

  /// The normal at @p point from its neighbourhood in the map. Reads only the
  /// map: safe on several threads.
  static Estimate estimate(const IMap &map, const Point &point);

  /// Gives every correspondence whose map point has no normal yet one, and
  /// stores the complete ones in the map. They are computed on @p executor
  /// (sequentially when it is null) and stored in correspondence order, so
  /// nothing depends on the thread count. The map must not change and nothing
  /// else may use it during the call.
  void fillMissing(IMap &map, Correspondences &correspondences,
                   const ParallelExecutor *executor = nullptr);

  /// Normal of the best-fit plane through `neighbors`. Exposed for testing.
  static std::optional<Eigen::Vector3d>
  fromNeighbors(std::span<const IMap::Neighbor> neighbors);

private:
  std::vector<std::uint32_t> missing_; ///< scratch: indexes of correspondences
  std::vector<Estimate> estimates_;    ///< scratch: one per missing_
};

} // namespace mslam
