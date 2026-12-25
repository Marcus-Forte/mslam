#pragma once

// `.pbscan` recordings (library slam_io): msensor's scans, IMU samples and
// camera frames.

#include "mslam/common/Points.hh"

#include "msensor/interface/ICamera.hh"
#include "msensor/interface/IImu.hh"

#include <cstddef>
#include <filesystem>
#include <functional>

namespace mslam {

/// Reads a `.pbscan` recording as one cloud: the points of every LiDAR scan
/// entry, appended in file order (IMU entries are skipped, nothing is deskewed
/// or transformed). Meaningful for a static recording. Throws
/// std::runtime_error if the file cannot be read.
PointCloud readPbscanPointCloud(const std::filesystem::path &path);

/// Reads the first @p num_scans LiDAR scans of a `.pbscan` recording as one
/// cloud and stops reading the file after them (so it is fast on a long
/// recording). Unlike readPbscanPointCloud() it drops the driver's misses
/// (points exactly at (0,0,0)) and, when @p min_distance >= 0, every point
/// closer than that to the sensor origin, as the preprocessing of the mapping
/// session does with `preprocessor.min_distance_to_center`: a point is kept if
/// `|p|^2 >= min_distance^2` in float arithmetic (a NaN point is dropped). A
/// negative @p min_distance only drops the misses. Nothing is deskewed or
/// transformed. @p num_scans larger than the recording reads all of it.
/// Throws std::runtime_error if the file cannot be read.
PointCloud readPbscanFirstScans(const std::filesystem::path &path,
                                std::size_t num_scans, float min_distance);

/// Replays a `.pbscan` recording in file order: every IMU entry goes to
/// @p on_imu and every LiDAR scan entry to @p on_scan (moved; the callback may
/// keep it). With @p on_frame every camera entry that is MJPEG with bytes goes
/// to it (the frames CameraRelay takes); without it they are passed over.
/// Throws std::runtime_error if the file cannot be read.
void replayRecording(
    const std::filesystem::path &path,
    const std::function<void(const msensor::IMUData &)> &on_imu,
    const std::function<void(Scan &&)> &on_scan,
    const std::function<void(msensor::CameraFrame &&)> &on_frame = {});

} // namespace mslam
