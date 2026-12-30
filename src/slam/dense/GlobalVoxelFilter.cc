#include "mslam/slam/dense/GlobalVoxelFilter.hh"

#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace mslam {

GlobalVoxelFilter::GlobalVoxelFilter(float voxel_size)
    : inverse_voxel_size_(1.0F / voxel_size) {
  if (!std::isfinite(voxel_size) || voxel_size <= 0.0F) {
    throw std::invalid_argument("Voxel size must be finite and positive");
  }
}

bool GlobalVoxelFilter::isFirst(const Point &point) {
  // floor(v) must fit an int for PointToVoxel() to be defined.
  constexpr float k_limit = 1.0e9F;
  const float x = point.x * inverse_voxel_size_;
  const float y = point.y * inverse_voxel_size_;
  const float z = point.z * inverse_voxel_size_;
  return std::fabs(x) < k_limit && std::fabs(y) < k_limit &&
         std::fabs(z) < k_limit && // also false for NaN
         occupied_.insert(PointToVoxel(point, inverse_voxel_size_)).second;
}

void GlobalVoxelFilter::apply(PointCloud &cloud) {
  std::size_t kept = 0;
  for (const auto &point : cloud) {
    if (isFirst(point)) {
      cloud[kept++] = point;
    }
  }
  cloud.resize(kept);
}

void GlobalVoxelFilter::apply(PointCloud &cloud, std::vector<Rgb> &colors) {
  std::size_t kept = 0;
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    if (isFirst(cloud[i])) {
      cloud[kept] = cloud[i];
      colors[kept] = colors[i];
      ++kept;
    }
  }
  cloud.resize(kept);
  colors.resize(kept);
}

} // namespace mslam
