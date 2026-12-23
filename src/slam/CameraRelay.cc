#include "mslam/slam/CameraRelay.hh"

#include "remote_camera_client.hh"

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
                   : Clock([] { return std::chrono::steady_clock::now(); })) {}

CameraRelay::~CameraRelay() { stopSampling(); }

void CameraRelay::startSampling() {
  std::lock_guard lock(client_mutex_);
  if (client_) {
    return;
  }
  // A RemoteCameraClient starts once, so each run has its own.
  client_ =
      std::make_unique<msensor::RemoteCameraClient>(address_, k_camera_queue);
  client_->setFrameCallback(
      [this](const sensors::CameraStreamReply &reply) { onFrame(reply); });
  client_->start();
  if (logger_) {
    logger_->info("Relaying the camera of the sensor server at {}", address_);
  }
}

void CameraRelay::stopSampling() {
  std::lock_guard lock(client_mutex_);
  if (!client_) {
    return;
  }
  // Joins the reader, which never takes this mutex.
  client_->stop();
  lost_before_ += client_->lostFrames();
  client_.reset();
}

void CameraRelay::setFrameCallback(FrameCallback callback) {
  callback_.setCallback(std::move(callback));
}

bool CameraRelay::isOpened() const {
  std::lock_guard lock(client_mutex_);
  return client_ != nullptr;
}

void CameraRelay::release() { stopSampling(); }

void CameraRelay::onFrame(const sensors::CameraStreamReply &reply) {
  const std::string &image = reply.image_data();
  if (reply.encoding() != sensors::MJPEG || image.empty()) {
    if (!unusable_reported_ && logger_) {
      logger_->warn("Camera {}: ignoring frames that are not MJPEG or are "
                    "empty (encoding {}, {} bytes)",
                    address_, static_cast<int>(reply.encoding()), image.size());
    }
    unusable_reported_ = true;
    return;
  }
  record(reply);
  if (!callback_.hasCallback()) {
    return; // nobody watches: don't copy the image
  }
  callback_.emit(msensor::CameraFrame{
      .header = {.timestamp = reply.header().timestamp(),
                 .sequence_number = reply.header().sequence_number()},
      .jpeg = {image.begin(), image.end()}});
}

void CameraRelay::record(const sensors::CameraStreamReply &reply) {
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
    width_ = reply.width();
    height_ = reply.height();
  }
  if (logger_ && first) {
    logger_->info("Camera {}: first frame, {}x{}, {} bytes", address_,
                  reply.width(), reply.height(), reply.image_data().size());
  } else if (logger_ && gap) {
    logger_->info("Camera {}: frames are back after {} ms, {}x{}, {} bytes",
                  address_, gap->count(), reply.width(), reply.height(),
                  reply.image_data().size());
  }
}

CameraStatus CameraRelay::cameraStatus() const {
  CameraStatus status;
  {
    std::lock_guard lock(client_mutex_);
    status.frames_lost =
        lost_before_ + (client_ ? client_->lostFrames() : std::uint64_t{0});
  }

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
