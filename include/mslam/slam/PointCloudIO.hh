#pragma once

// A point cloud from either kind of file. PLY reading and writing is in
// PlyIO.hh, the `.pbscan` recordings in PbscanIO.hh.

#include "mslam/slam/PbscanIO.hh"
#include "mslam/slam/PlyIO.hh"

#include <filesystem>

namespace mslam {

/// Reads @p path as `.ply` (readPlyPointCloud) or `.pbscan`
/// (readPbscanPointCloud), chosen by the extension (case-sensitive).
/// \throws std::runtime_error for any other extension.
PointCloud readPointCloud(const std::filesystem::path &path);

} // namespace mslam
