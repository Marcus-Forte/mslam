#include "mslam/slam/CameraRelay.hh"

#include "msensor/conversions/camera_conversions.hh"
#include "remote_sensors.hh"

#include <algorithm>
#include <utility>

namespace {

// Latest wins: a frame the relay could not take in time is of no use.
constexpr std::uint32_t k_camera_queue = 1;

} // namespace

namespace mslam {

CameraRelay::CameraRelay(std::string address,
                         std::shared_ptr<spdlog::logger> logger, Clock clock)
    : address_(std::move(address)), logger_(std::move(logger)),
      clock_(clock ? std::move(clock)
                   : Clock([] { return std::chrono::steady_clock::now(); })),
      // A connection of its own, apart from the LiDAR's and the IMU's.
      camera_(std::make_unique<msensor::RemoteCamera>(
          msensor::ServerConnection(address_), k_camera_queue)) {
  camera_->setFrameCallback(
      [this](msensor::CameraFrame frame) { onFrame(std::move(frame)); });
}

CameraRelay::~CameraRelay() = default;

void CameraRelay::startSampling() {
  if (camera_->isOpened()) {
    return;
  }
  camera_->startSampling();
  if (logger_) {
    logger_->info("Relaying the camera of the sensor server at {}", address_);
  }
}

void CameraRelay::stopSampling() { camera_->stopSampling(); }

void CameraRelay::setFrameCallback(FrameCallback callback) {
  callback_.setCallback(std::move(callback));
}

bool CameraRelay::isOpened() const { return camera_->isOpened(); }

void CameraRelay::release() { stopSampling(); }

void CameraRelay::onFrame(msensor::CameraFrame frame) {
  if (frame.jpeg.empty()) {
    if (!unusable_reported_ && logger_) {
      logger_->warn("Camera {}: ignoring frames without a JPEG image (not "
                    "MJPEG, or empty)",
                    address_);
    }
    unusable_reported_ = true;
    return;
  }
  record(frame);
  callback_.emit(std::move(frame));
}

void CameraRelay::record(const msensor::CameraFrame &frame) {
  const auto size = msensor::jpegSize(frame.jpeg);
  const auto now = clock_();
  bool first = false;
  std::optional<std::chrono::milliseconds> gap;
  {
    std::lock_guard lock(stats_mutex_);
    first = frames_received_ == 0;
    if (!arrivals_.empty() && now - arrivals_.back() > kCameraReceivingMaxAge) {
      gap = std::chrono::duration_cast<std::chrono::milliseconds>(
          now - arrivals_.back());
      arrivals_.clear(); // the gap is not part of the rate
    }
    while (!arrivals_.empty() && now - arrivals_.front() > kCameraRateWindow) {
      arrivals_.pop_front();
    }
    arrivals_.push_back(now);
    ++frames_received_;
    width_ = size.width;
    height_ = size.height;
  }
  if (logger_ && first) {
    logger_->info("Camera {}: first frame, {}x{}, {} bytes", address_,
                  size.width, size.height, frame.jpeg.size());
  } else if (logger_ && gap) {
    logger_->info("Camera {}: frames are back after {} ms, {}x{}, {} bytes",
                  address_, gap->count(), size.width, size.height,
                  frame.jpeg.size());
  }
}

CameraStatus CameraRelay::cameraStatus() const {
  CameraStatus status;
  status.frames_lost = camera_->lost();

  std::lock_guard lock(stats_mutex_);
  // Read under the lock, so no arrival is later than `now`.
  const auto now = clock_();
  if (!arrivals_.empty()) {
    status.frame_age = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - arrivals_.back());
  }
  status.feed = classifyCameraFeed(status.frame_age);
  status.frames_received = frames_received_;
  status.width = width_;
  status.height = height_;

  if (status.feed == CameraFeed::Receiving && arrivals_.size() > 1) {
    using Seconds = std::chrono::duration<double>;
    const Seconds span = arrivals_.back() - arrivals_.front();
    if (span > Seconds::zero()) {
      const auto intervals = static_cast<double>(arrivals_.size() - 1);
      // Once the next frame is overdue the rate falls, instead of staying at
      // its old value until the feed is stale.
      const Seconds overdue = std::max(
          Seconds::zero(), Seconds(now - arrivals_.back()) - span / intervals);
      status.rate_hz = intervals / (span + overdue).count();
    }
  }
  return status;
}

} // namespace mslam
