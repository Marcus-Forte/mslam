#include "mslam/slam/dense/DepthImage.hh"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace mslam {

namespace {

/// A point this much farther than the nearest surface is still part of it: the
/// thickness of a surface in the cloud, and its slope within a cell.
constexpr float k_tolerance = 0.05F; // m
constexpr float k_tolerance_per_depth = 0.03F;

int cellOf(float pixel) {
  return static_cast<int>(std::floor((pixel + 0.5F) / DepthImage::kCellSize));
}

} // namespace

DepthImage::DepthImage(unsigned int width, unsigned int height)
    : columns_(cellOf(static_cast<float>(width) - 1.0F) + 1),
      rows_(cellOf(static_cast<float>(height) - 1.0F) + 1),
      depths_(static_cast<std::size_t>(columns_) *
              static_cast<std::size_t>(rows_)) {
  clear();
}

void DepthImage::clear() {
  std::ranges::fill(depths_, std::numeric_limits<float>::infinity());
}

void DepthImage::add(const ImagePoint &centre, float radius) {
  const int first_column = std::max(cellOf(centre.column - radius), 0);
  const int last_column =
      std::min(cellOf(centre.column + radius), columns_ - 1);
  const int first_row = std::max(cellOf(centre.row - radius), 0);
  const int last_row = std::min(cellOf(centre.row + radius), rows_ - 1);
  for (int row = first_row; row <= last_row; ++row) {
    for (int column = first_column; column <= last_column; ++column) {
      float &depth = depths_[static_cast<std::size_t>(row * columns_ + column)];
      depth = std::min(depth, centre.depth);
    }
  }
}

bool DepthImage::isVisible(const ImagePoint &point) const {
  const float nearest = depths_[static_cast<std::size_t>(
      cellOf(point.row) * columns_ + cellOf(point.column))];
  return point.depth <= nearest * (1.0F + k_tolerance_per_depth) + k_tolerance;
}

} // namespace mslam
