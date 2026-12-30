#include "mslam/slam/SensorInput.hh"

#include <stdexcept>
#include <utility>

namespace mslam {

SensorInput::SensorInput(std::shared_ptr<msensor::ILidar> lidar,
                         std::shared_ptr<msensor::IImu> imu, bool with_lidar,
                         bool with_imu, SensorInputOptions options)
    : scans_(std::make_shared<SensorQueue<std::shared_ptr<const Scan>>>(
          options.max_queued_scans, options.overflow)),
      imus_(std::make_shared<SensorQueue<msensor::IMUData>>(
          options.max_queued_imus, options.overflow)) {
  // Assign before registering so the destructor unregisters even if the
  // second registration throws.
  lidar_ = std::move(lidar);
  imu_ = std::move(imu);

  if (with_lidar) {
    if (!lidar_) {
      throw std::invalid_argument("LiDAR sensor is required for live SLAM");
    }
    lidar_->setScanCallback(
        [scans = scans_, sink = options.sink](const Scan &scan) {
          auto shared = std::make_shared<const Scan>(scan);
          if (sink) {
            sink->record(shared);
          }
          scans->push(std::move(shared));
        });
  }
  if (with_imu) {
    if (!imu_) {
      throw std::invalid_argument("IMU sensor is required for live SLAM");
    }
    imu_->setImuCallback(
        [imus = imus_, sink = options.sink](const msensor::IMUData &data) {
          if (sink) {
            sink->record(data);
          }
          imus->push(data);
        });
  }
}

SensorInput::~SensorInput() {
  // Release a callback that is waiting for room first: unregistering waits for
  // a running callback to return.
  scans_->close();
  imus_->close();

  if (lidar_) {
    lidar_->setScanCallback({});
  }
  if (imu_) {
    imu_->setImuCallback({});
  }
}

std::shared_ptr<const Scan> SensorInput::nextScan() {
  return scans_->pop().value_or(nullptr);
}

std::optional<msensor::IMUData> SensorInput::nextImu() { return imus_->pop(); }

std::size_t SensorInput::droppedScans() const { return scans_->dropped(); }

} // namespace mslam
