#pragma once

// deskewInto() as a function returning a new scan, which is what the tests
// compare; production code deskews into its own buffers.

#include "mslam/slam/Deskew.hh"

#include <memory>
#include <vector>

namespace test {

/// A copy of @p scan deskewed by mslam::deskewInto(): the header is kept, and
/// so are the points if no IMU sample falls inside the scan window.
inline std::shared_ptr<mslam::Scan>
deskew(const mslam::Scan &scan,
       const std::vector<msensor::IMUData> &imu_samples, double delta_t,
       const std::shared_ptr<spdlog::logger> &logger = nullptr) {
  auto result = std::make_shared<mslam::Scan>();
  result->header = scan.header;
  if (!mslam::deskewInto(scan, imu_samples, delta_t, logger, result->points)) {
    result->points = scan.points;
  }
  return result;
}

} // namespace test
