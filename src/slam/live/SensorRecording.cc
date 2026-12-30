#include "mslam/slam/live/SensorRecording.hh"

#include "msensor/file/file.hh"

#include <cerrno>
#include <chrono>
#include <exception>
#include <fmt/format.h>
#include <system_error>
#include <type_traits>
#include <utility>

namespace mslam {

SensorRecording::SensorRecording(std::filesystem::path file,
                                 std::shared_ptr<spdlog::logger> logger,
                                 std::size_t queue_depth)
    : file_(std::move(file)), logger_(std::move(logger)),
      recorder_(std::make_unique<msensor::ScanRecorder>(
          std::make_shared<msensor::File>())),
      queue_(queue_depth, SensorOverflow::DropOldest) {
  recorder_->start(file_.string());
  thread_ = std::thread([this] { writeLoop(); });
}

SensorRecording::~SensorRecording() {
  if (thread_.joinable()) {
    finish();
  }
}

void SensorRecording::record(std::shared_ptr<const Scan> scan) {
  push(std::move(scan));
}

void SensorRecording::record(const msensor::IMUData &imu) { push(imu); }

void SensorRecording::record(
    std::shared_ptr<const msensor::CameraFrame> frame) {
  push(std::move(frame));
}

void SensorRecording::push(Sample sample) {
  if (!failed_.load()) {
    queue_.push(std::move(sample));
  }
}

std::string SensorRecording::finish() {
  finishing_.store(true);
  thread_.join();
  recorder_.reset();
  if (empty_) {
    std::error_code error;
    std::filesystem::remove(file_, error);
    if (error) {
      logger_->warn("Cannot remove the empty {}: {}", file_.string(),
                    error.message());
    }
  }
  std::string missing;
  if (const std::size_t lost = queue_.dropped(); lost > 0) {
    missing = fmt::format("{} samples of the raw data were lost because the "
                          "disk was too slow",
                          lost);
  }
  if (!error_.empty()) {
    missing += fmt::format("{}the raw data ends early: {}",
                           missing.empty() ? "" : "; ", error_);
  }
  if (!missing.empty()) {
    logger_->warn("{}", missing);
  }
  return missing;
}

void SensorRecording::writeLoop() {
  while (true) {
    // Read first: nothing recorded before finish() is left in the queue.
    const bool finishing = finishing_.load();
    while (const auto sample = queue_.pop()) {
      write(*sample);
    }
    if (finishing) {
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
}

void SensorRecording::write(const Sample &sample) {
  if (!recorder_) {
    return;
  }
  errno = 0;
  try {
    std::visit(
        [this](const auto &value) {
          if constexpr (std::is_same_v<std::decay_t<decltype(value)>,
                                       msensor::IMUData>) {
            recorder_->record(value);
          } else {
            recorder_->record(*value);
          }
        },
        sample);
    empty_ = false;
    std::error_code unknown;
    if (const auto size = std::filesystem::file_size(file_, unknown);
        !unknown) {
      whole_bytes_ = size;
    }
  } catch (const std::exception &error) {
    error_ = errno != 0 ? std::system_category().message(errno) : error.what();
    failed_.store(true);
    logger_->error("Cannot write the raw data to {}: {}; it ends here",
                   file_.string(), error_);
    recorder_.reset(); // closes the file
    // A reader refuses a file that ends within an entry.
    std::error_code cut;
    std::filesystem::resize_file(file_, whole_bytes_, cut);
    if (cut) {
      logger_->error("Cannot cut {} back to its last whole entry: {}",
                     file_.string(), cut.message());
    }
  }
}

} // namespace mslam
