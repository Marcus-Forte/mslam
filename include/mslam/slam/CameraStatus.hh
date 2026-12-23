#pragma once

#include "mslam/slam/SensorStatus.hh"

#include <chrono>
#include <cstdint>
#include <optional>

namespace mslam {

/// State of the camera feed the SLAM server receives, as reported to viewers.
enum class CameraFeed {
  Unknown,   ///< No status source attached.
  Off,       ///< No camera relay: off in the config, or an on-board sensor.
  NoFrames,  ///< The relay runs, but no frame arrived lately (or ever).
  Receiving, ///< Frames are arriving.
};

/// Frames count as arriving under the same age limit as LiDAR and IMU samples.
constexpr std::chrono::milliseconds kCameraReceivingMaxAge =
    kSensorStreamingMaxAge;

/// The frame rate is that of the arrivals in this last stretch of time.
constexpr std::chrono::milliseconds kCameraRateWindow{3000};

/// Classifies a running relay from the age of its last frame (empty = none
/// yet).
inline CameraFeed
classifyCameraFeed(std::optional<std::chrono::milliseconds> frame_age,
                   std::chrono::milliseconds max_age = kCameraReceivingMaxAge) {
  return frame_age.has_value() && *frame_age <= max_age ? CameraFeed::Receiving
                                                        : CameraFeed::NoFrames;
}

struct CameraStatus {
  CameraFeed feed = CameraFeed::Unknown;
  std::optional<std::chrono::milliseconds> frame_age;
  std::uint64_t frames_received = 0;
  /// Gaps in the frames' sequence numbers.
  std::uint64_t frames_lost = 0;
  double rate_hz = 0.0;    ///< 0 when unknown (and when not Receiving).
  std::uint32_t width = 0; ///< Of the last frame.
  std::uint32_t height = 0;
};

/// Read-only view of the camera feed, callable from any thread (the gRPC
/// server's handlers).
class ICameraStatus {
public:
  virtual ~ICameraStatus() = default;
  virtual CameraStatus cameraStatus() const = 0;
};

} // namespace mslam
