#include "mslam/slam/PbscanIO.hh"

#include "msensor/conversions/camera_conversions.hh"
#include "msensor/conversions/lidar_imu_conversions.hh"
#include "msensor/recorder/scan_player.hh"

#include <utility>

namespace mslam {

PointCloud readPbscanPointCloud(const std::filesystem::path &path) {
  msensor::ScanPlayer player{path};
  PointCloud cloud;
  while (player.next()) {
    const auto &entry = player.getLastEntry();
    if (entry.entry_case() != sensors::RecordingEntry::kScan) {
      continue;
    }
    const auto scan = msensor::fromProtobuf(entry.scan());
    cloud.insert(cloud.end(), scan.points.begin(), scan.points.end());
  }
  return cloud;
}

PointCloud readPbscanFirstScans(const std::filesystem::path &path,
                                std::size_t num_scans, float min_distance) {
  PointCloud cloud;
  if (num_scans == 0) {
    return cloud;
  }
  msensor::ScanPlayer player{path};
  const bool range_test = min_distance >= 0.0F;
  const float min_distance_squared = min_distance * min_distance;
  std::size_t scans_read = 0;
  while (scans_read < num_scans && player.next()) {
    const auto &entry = player.getLastEntry();
    if (entry.entry_case() != sensors::RecordingEntry::kScan) {
      continue;
    }
    ++scans_read;
    const auto scan = msensor::fromProtobuf(entry.scan());
    for (const auto &point : scan.points) {
      if (isMiss(point)) {
        continue;
      }
      const float squared = squaredRange(point);
      if (!range_test || squared >= min_distance_squared) {
        cloud.push_back(point);
      }
    }
  }
  return cloud;
}

void replayRecording(
    const std::filesystem::path &path,
    const std::function<void(const msensor::IMUData &)> &on_imu,
    const std::function<void(Scan &&)> &on_scan,
    const std::function<void(msensor::CameraFrame &&)> &on_frame) {
  msensor::ScanPlayer player{path};
  while (player.next()) {
    const auto &entry = player.getLastEntry();
    if (entry.entry_case() == sensors::RecordingEntry::kImu) {
      on_imu(msensor::fromProtobuf(entry.imu()));
    } else if (entry.entry_case() == sensors::RecordingEntry::kScan) {
      on_scan(msensor::fromProtobuf(entry.scan()));
    } else if (on_frame &&
               entry.entry_case() == sensors::RecordingEntry::kCamera) {
      auto frame = msensor::fromProtobuf(entry.camera());
      if (!frame.jpeg.empty()) {
        on_frame(std::move(frame));
      }
    }
  }
}

} // namespace mslam
