#pragma once

#include "mslam/common/Points.hh"
#include "mslam/map/Voxel.hh"

#include <tsl/robin_set.h>

#include <cstddef>
#include <vector>

namespace mslam {

/// Keeps the first point of each voxel over everything given to apply(), in
/// the order given. Memory is bounded by the occupied voxels. A point whose
/// voxel index does not fit an int (or is not finite) is dropped.
class GlobalVoxelFilter {
public:
  /// \throws std::invalid_argument if @p voxel_size is not finite and > 0.
  explicit GlobalVoxelFilter(float voxel_size);

  /// Removes from @p cloud the points whose voxel was seen before (in place,
  /// order kept).
  void apply(PointCloud &cloud);
  /// The same for points with a colour each: @p colors keeps those of the
  /// points kept.
  void apply(PointCloud &cloud, std::vector<Rgb> &colors);

  std::size_t occupiedVoxels() const { return occupied_.size(); }

private:
  /// True for the first point of its voxel.
  bool isFirst(const Point &point);

  float inverse_voxel_size_;
  tsl::robin_set<Voxel3> occupied_;
};

} // namespace mslam
