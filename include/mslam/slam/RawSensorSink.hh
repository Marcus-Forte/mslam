#pragma once

#include "mslam/common/Points.hh"

#include "msensor/interface/ICamera.hh"
#include "msensor/interface/IImu.hh"

namespace mslam {

/// Takes the sensor data as it arrives, before SLAM does anything with it.
/// Thread-safe; record() never waits for a disk.
class RawSensorSink {
public:
  virtual ~RawSensorSink() = default;

  virtual void record(const Scan &scan) = 0;
  virtual void record(const msensor::IMUData &imu) = 0;
  virtual void record(const msensor::CameraFrame &frame) = 0;
};

} // namespace mslam
