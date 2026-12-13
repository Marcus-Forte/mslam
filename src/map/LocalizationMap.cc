#include "mslam/map/LocalizationMap.hh"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace mslam {

namespace {

// @p label is "" for the fine map and "coarse " for the coarse one.
void validateMap(const char *label, float voxel_size,
                 std::size_t max_points_per_voxel, int search_radius) {
  if (!std::isfinite(voxel_size) || !(voxel_size > 0.0F)) {
    throw std::invalid_argument(std::string("LocalizationMap: the ") + label +
                                "voxel size must be finite and greater than 0");
  }
  if (max_points_per_voxel == 0) {
    throw std::invalid_argument(std::string("LocalizationMap: ") + label +
                                "max points per voxel must be at least 1");
  }
  if (search_radius < 0 || search_radius > VoxelHashMap::kMaxAdjacentVoxels) {
    throw std::invalid_argument(
        std::string("LocalizationMap: the ") + label +
        "search radius must be in [0, " +
        std::to_string(VoxelHashMap::kMaxAdjacentVoxels) + "]");
  }
}

void validate(const LocalizationMapParameters &parameters) {
  validateMap("", parameters.voxel_size, parameters.max_points_per_voxel,
              parameters.search_radius);
  if (parameters.coarse) {
    validateMap("coarse ", parameters.coarse->voxel_size,
                parameters.coarse->max_points_per_voxel,
                parameters.coarse->search_radius);
  }
}

} // namespace

LocalizationMap
LocalizationMap::build(std::vector<std::shared_ptr<const PointCloud>> clouds,
                       const LocalizationMapParameters &parameters,
                       bool publish) {
  validate(parameters);

  LocalizationMap frozen;
  auto map = std::make_shared<VoxelHashMap>(parameters.voxel_size,
                                            parameters.max_points_per_voxel);
  map->setNumAdjacentVoxelSearch(parameters.search_radius);
  std::shared_ptr<VoxelHashMap> coarse;
  if (parameters.coarse) {
    coarse = std::make_shared<VoxelHashMap>(
        parameters.coarse->voxel_size, parameters.coarse->max_points_per_voxel);
    coarse->setNumAdjacentVoxelSearch(parameters.coarse->search_radius);
  }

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
    if (coarse) {
      statistics.coarse_points += coarse->addScan(*cloud).size();
    }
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
    throw std::invalid_argument(
        "LocalizationMap: the map would be empty (no point "
        "was kept)");
  }

  statistics.bounds_min = low;
  statistics.bounds_max = high;
  const auto memory = map->memoryStatistics();
  statistics.voxels = memory.voxels;
  statistics.pool_bytes = memory.pool_bytes;
  statistics.table_bytes = memory.table_bytes;

  if (coarse) {
    const auto coarse_memory = coarse->memoryStatistics();
    statistics.coarse_voxels = coarse_memory.voxels;
    statistics.coarse_pool_bytes = coarse_memory.pool_bytes;
    statistics.coarse_table_bytes = coarse_memory.table_bytes;
    coarse->freeze();
    frozen.coarse_map_ = std::move(coarse);
  }

  map->freeze();
  frozen.map_ = std::move(map);
  return frozen;
}

LocalizationMap LocalizationMap::forStartup(
    std::vector<std::shared_ptr<const PointCloud>> clouds,
    const LocalizationMapParameters &parameters) {
  return build(std::move(clouds), parameters, true);
}

LocalizationMap LocalizationMap::forSwitch(
    std::vector<std::shared_ptr<const PointCloud>> clouds,
    const LocalizationMapParameters &parameters) {
  return build(std::move(clouds), parameters, false);
}

const IMap &LocalizationMap::map() const {
  if (!map_) {
    throw std::logic_error(
        "LocalizationMap::map: the map was released for mapping");
  }
  return *map_;
}

const VoxelHashMap &LocalizationMap::coarseMap() const {
  if (!coarse_map_) {
    throw std::logic_error(
        "LocalizationMap::coarseMap: there is no coarse map (not "
        "requested, or released for mapping)");
  }
  return *coarse_map_;
}

std::shared_ptr<const VoxelHashMap> LocalizationMap::sharedMap() const {
  if (!map_) {
    throw std::logic_error(
        "LocalizationMap::sharedMap: the map was released for mapping");
  }
  return map_;
}

std::shared_ptr<IMap> LocalizationMap::registrationMap() const {
  if (!map_) {
    throw std::logic_error(
        "LocalizationMap::registrationMap: the map was released for mapping");
  }
  return map_;
}

std::shared_ptr<VoxelHashMap> LocalizationMap::releaseForMapping() {
  if (!map_) {
    throw std::logic_error(
        "LocalizationMap::releaseForMapping: the map was already released");
  }
  map_->unfreeze();
  chunks_.clear();
  statistics_.chunk_bytes = 0;
  coarse_map_.reset();
  statistics_.coarse_points = 0;
  statistics_.coarse_voxels = 0;
  statistics_.coarse_pool_bytes = 0;
  statistics_.coarse_table_bytes = 0;
  return std::exchange(map_, nullptr);
}

} // namespace mslam
