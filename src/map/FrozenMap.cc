#include "mslam/map/FrozenMap.hh"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace mslam {

namespace {

void validate(const FrozenMapParameters &parameters) {
  if (!std::isfinite(parameters.voxel_size) ||
      !(parameters.voxel_size > 0.0F)) {
    throw std::invalid_argument("FrozenMap: the voxel size must be finite and "
                                "greater than 0");
  }
  if (parameters.max_points_per_voxel == 0) {
    throw std::invalid_argument(
        "FrozenMap: max points per voxel must be at least 1");
  }
  if (parameters.search_radius < 0 ||
      parameters.search_radius > VoxelHashMap::kMaxAdjacentVoxels) {
    throw std::invalid_argument(
        "FrozenMap: the search radius must be in [0, " +
        std::to_string(VoxelHashMap::kMaxAdjacentVoxels) + "]");
  }
}

} // namespace

FrozenMap
FrozenMap::build(std::vector<std::shared_ptr<const PointCloud>> clouds,
                 const FrozenMapParameters &parameters, bool publish) {
  validate(parameters);

  FrozenMap frozen;
  auto map = std::make_shared<VoxelHashMap>(parameters.voxel_size,
                                            parameters.max_points_per_voxel);
  map->setNumAdjacentVoxelSearch(parameters.search_radius);

  Statistics &statistics = frozen.statistics_;
  std::array<float, 3> low{};
  std::array<float, 3> high{};
  PointCloud open_chunk; // what addScan kept, not yet a full chunk

  const auto close_chunk = [&] {
    if (!open_chunk.empty()) {
      frozen.statistics_.chunk_bytes += open_chunk.capacity() * sizeof(Point);
      frozen.chunks_.push_back(
          std::make_shared<const PointCloud>(std::move(open_chunk)));
      open_chunk = PointCloud();
    }
  };

  for (auto &cloud : clouds) {
    if (!cloud) {
      continue;
    }
    statistics.points_read += cloud->size();
    const PointCloud kept = map->addScan(*cloud);
    cloud.reset(); // the input is released as soon as it is in the map
    for (const Point &point : kept) {
      if (statistics.points_kept == 0) {
        low = high = {point.x, point.y, point.z};
      } else {
        low = {std::min(low[0], point.x), std::min(low[1], point.y),
               std::min(low[2], point.z)};
        high = {std::max(high[0], point.x), std::max(high[1], point.y),
                std::max(high[2], point.z)};
      }
      ++statistics.points_kept;
      if (publish) {
        if (open_chunk.empty()) {
          open_chunk.reserve(kMaxChunkPoints);
        }
        open_chunk.push_back(point);
        if (open_chunk.size() == kMaxChunkPoints) {
          close_chunk();
        }
      }
    }
  }
  if (publish) {
    // The last chunk is trimmed: only a full one keeps its reserve.
    if (!open_chunk.empty()) {
      open_chunk.shrink_to_fit();
    }
    close_chunk();
  }
  clouds.clear();

  if (statistics.points_kept == 0) {
    throw std::invalid_argument("FrozenMap: the map would be empty (no point "
                                "was kept)");
  }

  statistics.bounds_min = low;
  statistics.bounds_max = high;
  const auto memory = map->memoryStatistics();
  statistics.voxels = memory.voxels;
  statistics.pool_bytes = memory.pool_bytes;
  statistics.table_bytes = memory.table_bytes;

  map->freeze();
  frozen.map_ = std::move(map);
  return frozen;
}

FrozenMap
FrozenMap::forStartup(std::vector<std::shared_ptr<const PointCloud>> clouds,
                      const FrozenMapParameters &parameters) {
  return build(std::move(clouds), parameters, true);
}

FrozenMap
FrozenMap::forSwitch(std::vector<std::shared_ptr<const PointCloud>> clouds,
                     const FrozenMapParameters &parameters) {
  return build(std::move(clouds), parameters, false);
}

const IMap &FrozenMap::map() const {
  if (!map_) {
    throw std::logic_error("FrozenMap::map: the map was released for mapping");
  }
  return *map_;
}

std::shared_ptr<const VoxelHashMap> FrozenMap::sharedMap() const {
  if (!map_) {
    throw std::logic_error(
        "FrozenMap::sharedMap: the map was released for mapping");
  }
  return map_;
}

std::shared_ptr<VoxelHashMap> FrozenMap::releaseForMapping() {
  if (!map_) {
    throw std::logic_error(
        "FrozenMap::releaseForMapping: the map was already released");
  }
  map_->unfreeze();
  chunks_.clear();
  statistics_.chunk_bytes = 0;
  return std::exchange(map_, nullptr);
}

} // namespace mslam
