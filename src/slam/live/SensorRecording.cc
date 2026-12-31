#include "mslam/slam/live/SensorRecording.hh"

#include "msensor/file/file.hh"

#include <fmt/format.h>
#include <system_error>
#include <utility>

namespace mslam {

SensorRecording::SensorRecording(std::filesystem::path file,
                                 std::shared_ptr<spdlog::logger> logger)
    : file_(std::move(file)), logger_(std::move(logger)),
      recorder_(std::make_shared<msensor::File>()) {
  recorder_.start(file_.string());
}

SensorRecording::~SensorRecording() {
  if (!finished_) {
    finish();
  }
}

void SensorRecording::record(const Scan &scan) { recorder_.record(scan); }

void SensorRecording::record(const msensor::IMUData &imu) {
  recorder_.record(imu);
}

void SensorRecording::record(const msensor::CameraFrame &frame) {
  recorder_.record(frame);
}

std::string SensorRecording::finish() {
  finished_ = true;
  recorder_.stop();
  std::error_code error;
  if (std::filesystem::file_size(file_, error) == 0) {
    std::filesystem::remove(file_, error);
    if (error) {
      logger_->warn("Cannot remove the empty {}: {}", file_.string(),
                    error.message());
    }
  }
  std::string missing;
  if (const std::size_t lost = recorder_.lost(); lost > 0) {
    missing = fmt::format("{} samples of the raw data were lost because the "
                          "disk was too slow",
                          lost);
  }
  if (const std::string reason = recorder_.error(); !reason.empty()) {
    missing += fmt::format("{}the raw data ends early: {}",
                           missing.empty() ? "" : "; ", reason);
  }
  if (!missing.empty()) {
    logger_->warn("{}", missing);
  }
  return missing;
}

} // namespace mslam
