#include "mslam/slam/dense/GlobalVoxelFilter.hh"

#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace mslam {

std::optional<Voxel3> voxelOf(const Point &point, float inverse_voxel_size) {
  // floor(v) must fit an int for PointToVoxel() to be defined.
  constexpr float k_limit = 1.0e9F;
  const auto fits = [&](float coordinate) { // false for NaN
    return std::fabs(coordinate * inverse_voxel_size) < k_limit;
  };
  if (!(fits(point.x) && fits(point.y) && fits(point.z))) {
    return std::nullopt;
  }
  return PointToVoxel(point, inverse_voxel_size);
}

GlobalVoxelFilter::GlobalVoxelFilter(float voxel_size)
    : inverse_voxel_size_(1.0F / voxel_size) {
  if (!std::isfinite(voxel_size) || voxel_size <= 0.0F) {
    throw std::invalid_argument("Voxel size must be finite and positive");
  }
}

void GlobalVoxelFilter::apply(PointCloud &cloud) {
  std::size_t kept = 0;
  for (const auto &point : cloud) {
    const auto voxel = voxelOf(point, inverse_voxel_size_);
    if (voxel && occupied_.insert(*voxel).second) {
      cloud[kept++] = point;
    }
  }
  cloud.resize(kept);
}

} // namespace mslam
