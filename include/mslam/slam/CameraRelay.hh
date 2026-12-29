#pragma once

#include "msensor/interface/CallbackSlot.hh"
#include "msensor/interface/ICamera.hh"
#include "mslam/slam/CameraStatus.hh"

#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <spdlog/logger.h>
#include <string>

namespace msensor {
class RemoteCamera;
}

namespace mslam {

/// The camera of a remote sensor server as a local msensor::ICamera, so that
/// SlamServer can serve it on its own port. It has its own connection and
/// reader thread and waits for nothing of the SLAM: it takes one subscription
/// from the sensor server whether or not anybody watches, counts what arrives,
/// and hands each frame (stamp, sequence number and JPEG bytes unchanged) to
/// the consumer without waiting for it. startSampling(), stopSampling() and
/// isOpened() belong to one thread; cameraStatus() may be called from any.
class CameraRelay final : public msensor::ICamera, public ICameraStatus {
public:
  using Clock = std::function<std::chrono::steady_clock::time_point()>;

  /// `clock` times the arrivals (empty: the steady clock).
  CameraRelay(std::string address, std::shared_ptr<spdlog::logger> logger,
              Clock clock = {});
  ~CameraRelay() override;

  CameraRelay(const CameraRelay &) = delete;
  CameraRelay &operator=(const CameraRelay &) = delete;

  /// Starts the reader thread, which connects and reconnects by itself.
  void startSampling() override;
  void stopSampling() override;
  /// The callback runs on the reader thread and must not block.
  void setFrameCallback(FrameCallback callback) override;
  /// True while sampling, whatever the state of the sensor server.
  bool isOpened() const override;
  void release() override;

  CameraStatus cameraStatus() const override;

private:
  void onFrame(msensor::CameraFrame frame);       // reader thread
  void record(const msensor::CameraFrame &frame); // reader thread

  const std::string address_;
  const std::shared_ptr<spdlog::logger> logger_;
  const Clock clock_;
  msensor::CallbackSlot<msensor::CameraFrame> callback_;

  mutable std::mutex stats_mutex_; // guards the statistics below
  /// Arrival times within kCameraRateWindow of the newest one, oldest first;
  /// restarted after a gap longer than kCameraReceivingMaxAge.
  std::deque<std::chrono::steady_clock::time_point> arrivals_;
  std::uint64_t frames_received_ = 0;
  std::uint32_t width_ = 0;
  std::uint32_t height_ = 0;

  bool unusable_reported_ = false; // reader thread only

  // Last: its reader thread is joined before the members its callback uses are
  // destroyed.
  const std::unique_ptr<msensor::RemoteCamera> camera_;
};

} // namespace mslam
