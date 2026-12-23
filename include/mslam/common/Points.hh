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

} // namespace mslam