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

std::shared_ptr<VoxelHashMap> makeVoxelMap(float voxel_size,
                                           std::size_t max_points_per_voxel,
                                           int search_radius) {
  auto map = std::make_shared<VoxelHashMap>(voxel_size, max_points_per_voxel);
  map->setNumAdjacentVoxelSearch(search_radius);
  return map;
}

/// The axis-aligned box of the points added; zeros before the first.
struct Bounds {
  std::array<float, 3> min{};
  std::array<float, 3> max{};
  bool empty = true;

  void add(const Point &point) {
    if (empty) {
      min = max = {point.x, point.y, point.z};
      empty = false;
      return;
    }
    min = {std::min(min[0], point.x), std::min(min[1], point.y),
           std::min(min[2], point.z)};
    max = {std::max(max[0], point.x), std::max(max[1], point.y),
           std::max(max[2], point.z)};
  }
};

/// Cuts the points added, in order, into clouds of at most
/// LocalizationMap::kMaxChunkPoints.
class Chunker {
public:
  void add(const Point &point) {
    if (open_.empty()) {
      open_.reserve(LocalizationMap::kMaxChunkPoints);
    }
    open_.push_back(point);
    if (open_.size() == LocalizationMap::kMaxChunkPoints) {
      close();
    }
  }

  /// Closes the last chunk, trimmed: only a full one keeps its reserve.
  void finish() {
    if (!open_.empty()) {
      open_.shrink_to_fit();
    }
    close();
  }

  std::vector<std::shared_ptr<const PointCloud>> takeChunks() {
    return std::move(chunks_);
  }
  /// Memory of the closed chunks.
  std::size_t bytes() const { return bytes_; }

private:
  void close() {
    if (!open_.empty()) {
      bytes_ += open_.capacity() * sizeof(Point);
      chunks_.push_back(std::make_shared<const PointCloud>(std::move(open_)));
      open_ = PointCloud();
    }
  }

  PointCloud open_;
  std::vector<std::shared_ptr<const PointCloud>> chunks_;
  std::size_t bytes_ = 0;
};

} // namespace

LocalizationMap
LocalizationMap::build(std::vector<std::shared_ptr<const PointCloud>> clouds,
                       const LocalizationMapParameters &parameters,
                       bool publish, std::span<const Eigen::Vector3f> normals) {
  validate(parameters);
  std::size_t points = 0;
  for (const auto &cloud : clouds) {
    points += cloud ? cloud->size() : 0;
  }
  if (!normals.empty() && normals.size() != points) {
    throw std::invalid_argument(
        "LocalizationMap: one normal per point, or none");
  }

  LocalizationMap frozen;
  auto map =
      makeVoxelMap(parameters.voxel_size, parameters.max_points_per_voxel,
                   parameters.search_radius);
  std::shared_ptr<VoxelHashMap> coarse;
  if (parameters.coarse) {
    coarse = makeVoxelMap(parameters.coarse->voxel_size,
                          parameters.coarse->max_points_per_voxel,
                          parameters.coarse->search_radius);
  }

  Statistics &statistics = frozen.statistics_;
  Bounds bounds;
  Chunker chunker; // of what addScan() kept, when it is published

  for (auto &cloud : clouds) {
    if (!cloud) {
      continue;
    }
    const auto cloud_normals =
        normals.empty()
            ? normals
            : normals.subspan(statistics.points_read, cloud->size());
    statistics.points_read += cloud->size();
    const PointCloud kept = map->addScan(*cloud, cloud_normals);
    if (coarse) {
      statistics.coarse_points += coarse->addScan(*cloud).size();
    }
    cloud.reset(); // the input is released as soon as it is in the map
    statistics.points_kept += kept.size();
    for (const Point &point : kept) {
      bounds.add(point);
      if (publish) {
        chunker.add(point);
      }
    }
  }
  if (publish) {
    chunker.finish();
    statistics.chunk_bytes = chunker.bytes();
    frozen.chunks_ = chunker.takeChunks();
  }
  clouds.clear();

  if (statistics.points_kept == 0) {
    throw std::invalid_argument(
        "LocalizationMap: the map would be empty (no point "
        "was kept)");
  }

  statistics.bounds_min = bounds.min;
  statistics.bounds_max = bounds.max;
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
    const LocalizationMapParameters &parameters,
    std::vector<Eigen::Vector3f> normals) {
  return build(std::move(clouds), parameters, true, normals);
}

LocalizationMap LocalizationMap::forSwitch(
    std::vector<std::shared_ptr<const PointCloud>> clouds,
    const LocalizationMapParameters &parameters) {
  return build(std::move(clouds), parameters, false, {});
}

const std::shared_ptr<VoxelHashMap> &
LocalizationMap::heldMap(const char *method) const {
  if (!map_) {
    throw std::logic_error(std::string("LocalizationMap::") + method +
                           ": the map was released for mapping");
  }
  return map_;
}

const IMap &LocalizationMap::map() const { return *heldMap("map"); }

IMap &LocalizationMap::map() { return *heldMap("map"); }

const VoxelHashMap &LocalizationMap::coarseMap() const {
  if (!coarse_map_) {
    throw std::logic_error(
        "LocalizationMap::coarseMap: there is no coarse map (not "
        "requested, or released for mapping)");
  }
  return *coarse_map_;
}

VoxelHashMap &LocalizationMap::coarseMap() {
  std::as_const(*this).coarseMap(); // throws when there is none
  return *coarse_map_;
}

std::shared_ptr<IMap> LocalizationMap::registrationMap() const {
  return heldMap("registrationMap");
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
