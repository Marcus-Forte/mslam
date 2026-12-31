#pragma once

// The raw sensor data of a run as a `.pbscan` (library slam_live).

#include "mslam/slam/RawSensorSink.hh"

#include "msensor/recorder/scan_recorder.hh"

#include <filesystem>
#include <memory>
#include <spdlog/logger.h>
#include <string>

namespace mslam {

/// Passes every sample on to a msensor::ScanRecorder, which writes the
/// `.pbscan` on threads of its own.
class SensorRecording final : public RawSensorSink {
public:
  /// Creates @p file.
  /// \throws std::runtime_error if it cannot.
  SensorRecording(std::filesystem::path file,
                  std::shared_ptr<spdlog::logger> logger);
  /// finish(), if it was not called.
  ~SensorRecording() override;
  SensorRecording(const SensorRecording &) = delete;
  SensorRecording &operator=(const SensorRecording &) = delete;

  void record(const Scan &scan) override;
  void record(const msensor::IMUData &imu) override;
  void record(const msensor::CameraFrame &frame) override;

  /// Writes what is queued and closes the file; one without a single entry is
  /// removed. Returns what is missing in the recording, as a short sentence for
  /// a person, and logs it as a warning; empty if nothing. Call it once nothing
  /// records any more.
  std::string finish();

private:
  const std::filesystem::path file_;
  std::shared_ptr<spdlog::logger> logger_;
  msensor::ScanRecorder recorder_;
  bool finished_ = false;
};

} // namespace mslam
