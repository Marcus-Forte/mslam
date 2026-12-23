#pragma once

#include "msensor/interface/ILidar.hh"
#include <utility>
#include <vector>

namespace mslam {

using PointCloud = msensor::PointCloud3I;
using Point = msensor::Point3I;
using Scan = msensor::Scan3DI;

// Correspondence layout: [source scan point, target map point].
using Correspondence = std::pair<Point, Point>;
using Correspondences = std::vector<Correspondence>;

/// Whether @p point is a miss: the driver writes an exact (0, 0, 0) for a beam
/// without a return.
inline bool isMiss(const Point &point) {
  return point.x == 0.0F && point.y == 0.0F && point.z == 0.0F;
}

/// The squared distance of @p point from the origin of its frame, in float (the
/// arithmetic of every range test).
inline float squaredRange(const Point &point) {
  return point.x * point.x + point.y * point.y + point.z * point.z;
}

} // namespace mslam