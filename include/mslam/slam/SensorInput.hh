#pragma once

#include "msensor/interface/IImu.hh"
#include "msensor/interface/ILidar.hh"
#include "mslam/common/Points.hh"
#include "mslam/slam/RawSensorSink.hh"
#include "mslam/slam/SensorQueue.hh"

#include <cstddef>
#include <memory>
#include <optional>

namespace mslam {

/// How a SensorInput takes its samples.
struct SensorInputOptions {
  std::size_t max_queued_scans = 1;
  std::size_t max_queued_imus = 1000;
  SensorOverflow overflow = SensorOverflow::DropOldest;
  /// Given every scan and IMU sample before it is queued, those the queue drops
  /// included. Must outlive the SensorInput. Null: none.
  RawSensorSink *sink = nullptr;
};

/**
 * @brief Uniform scan / IMU source for the SLAM loop.
 *
 * Registers callbacks on the live sensors, buffers the latest samples in
 * bounded queues, and unregisters the callbacks on destruction. With
 * SensorOverflow::Block a callback waits for room instead of dropping; the
 * destructor releases a waiting callback (its sample is discarded) before it
 * unregisters, so a blocked source never deadlocks shutdown.
 */
class SensorInput {
public:
  /**
   * @throws std::invalid_argument if a required sensor is missing.
   */
  SensorInput(std::shared_ptr<msensor::ILidar> lidar,
              std::shared_ptr<msensor::IImu> imu, bool with_lidar,
              bool with_imu, SensorInputOptions options = {});
  ~SensorInput();

  SensorInput(const SensorInput &) = delete;
  SensorInput &operator=(const SensorInput &) = delete;

  /// Next available scan, or nullptr if none is ready.
  std::shared_ptr<const Scan> nextScan();
  /// Next available IMU sample, or std::nullopt if none is ready.
  std::optional<msensor::IMUData> nextImu();

  /// Scans that were replaced in the queue before being taken, so far.
  std::size_t droppedScans() const;

private:
  // Sensors whose callbacks this object owns.
  std::shared_ptr<msensor::ILidar> lidar_;
  std::shared_ptr<msensor::IImu> imu_;
  // Shared with the callbacks.
  std::shared_ptr<SensorQueue<std::shared_ptr<const Scan>>> scans_;
  std::shared_ptr<SensorQueue<msensor::IMUData>> imus_;
};

} // namespace mslam
