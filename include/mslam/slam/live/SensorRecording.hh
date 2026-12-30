#pragma once

// The raw sensor data of a run as a `.pbscan` (library slam_live).

#include "mslam/slam/RawSensorSink.hh"
#include "mslam/slam/SensorQueue.hh"

#include "msensor/recorder/scan_recorder.hh"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <spdlog/logger.h>
#include <string>
#include <thread>
#include <variant>

namespace mslam {

/// Writes what it is given into a `.pbscan`, on a thread of its own. A disk
/// that cannot keep up loses the oldest of the queued samples. After a write
/// error (a full disk) the file ends at its last whole entry and nothing more
/// is written.
class SensorRecording final : public RawSensorSink {
public:
  /// About 18 s of the Mid360's data.
  static constexpr std::size_t kQueueDepth = 4096;

  /// Creates @p file.
  /// \throws std::runtime_error if it cannot.
  SensorRecording(std::filesystem::path file,
                  std::shared_ptr<spdlog::logger> logger,
                  std::size_t queue_depth = kQueueDepth);
  /// finish(), if it was not called.
  ~SensorRecording() override;
  SensorRecording(const SensorRecording &) = delete;
  SensorRecording &operator=(const SensorRecording &) = delete;

  void record(std::shared_ptr<const Scan> scan) override;
  void record(const msensor::IMUData &imu) override;
  void record(std::shared_ptr<const msensor::CameraFrame> frame) override;

  /// Writes what is queued and closes the file; one without a single entry is
  /// removed. Returns what is missing in the recording, as a short sentence for
  /// a person, and logs it as a warning; empty if nothing. Call it once nothing
  /// records any more.
  std::string finish();

private:
  using Sample = std::variant<std::shared_ptr<const Scan>, msensor::IMUData,
                              std::shared_ptr<const msensor::CameraFrame>>;

  void push(Sample sample);
  void writeLoop();
  /// Writer thread.
  void write(const Sample &sample);

  const std::filesystem::path file_;
  std::shared_ptr<spdlog::logger> logger_;
  /// The writer thread's while it runs. Null after a write error.
  std::unique_ptr<msensor::ScanRecorder> recorder_;
  std::uintmax_t whole_bytes_ = 0; ///< up to the end of the last whole entry
  bool empty_ = true;
  std::string error_; ///< why it ends early
  SensorQueue<Sample> queue_;
  std::atomic<bool> failed_{false};
  std::atomic<bool> finishing_{false};
  std::thread thread_; ///< last: it uses the members above
};

} // namespace mslam
