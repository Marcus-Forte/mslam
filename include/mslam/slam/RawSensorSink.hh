#pragma once

#include "mslam/common/Points.hh"

#include "msensor/interface/ICamera.hh"
#include "msensor/interface/IImu.hh"

#include <memory>

namespace mslam {

/// Takes the sensor data as it arrives, before SLAM does anything with it.
/// Thread-safe; record() never waits.
class RawSensorSink {
public:
  virtual ~RawSensorSink() = default;

  virtual void record(std::shared_ptr<const Scan> scan) = 0;
  virtual void record(const msensor::IMUData &imu) = 0;
  virtual void record(std::shared_ptr<const msensor::CameraFrame> frame) = 0;
};

} // namespace mslam
