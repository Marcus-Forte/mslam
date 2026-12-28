#include "mslam/slam/PointCloudIO.hh"
#include "mslam/slam/PbscanIO.hh"
#include "mslam/slam/PlyIO.hh"

#include <stdexcept>

namespace mslam {

PointCloud readPointCloud(const std::filesystem::path &path) {
  const auto extension = path.extension().string();
  if (extension == ".ply") {
    return readPlyPointCloud(path);
  }
  if (extension == ".pbscan") {
    return readPbscanPointCloud(path);
  }
  throw std::runtime_error("Unsupported point cloud file (expected .ply or "
                           ".pbscan): " +
                           path.string());
}

} // namespace mslam
