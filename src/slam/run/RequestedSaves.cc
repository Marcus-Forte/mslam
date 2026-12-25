#include "mslam/slam/run/RequestedSaves.hh"

#include <ctime>
#include <spdlog/fmt/fmt.h>
#include <stdexcept>
#include <system_error>
#include <utility>

namespace mslam {

RequestedSaves::RequestedSaves(const SlamConfiguration &config,
                               ConfigSource source, RunSource run_source,
                               std::shared_ptr<spdlog::logger> logger)
    : runs_folder_(config.runs_folder),
      saver_(config, std::move(source), std::move(run_source),
             std::move(logger)) {
  makeFolder(); // fails now rather than at the first save; removed at once
}

std::string RequestedSaves::requestSave() {
  const std::lock_guard lock(mutex_);
  if (!open_) {
    throw std::runtime_error("mslam is starting or ending");
  }
  const SaveStatus last = saver_.status();
  if (last.state == SaveState::Saving) {
    throw std::runtime_error("another save is under way: " + last.folder);
  }
  std::unique_ptr<RunWriter> writer = makeFolder();
  std::string name = writer->folder().filename().string();
  saver_.request(std::move(writer));
  return name;
}

void RequestedSaves::open() {
  const std::lock_guard lock(mutex_);
  open_ = true;
}

void RequestedSaves::close() {
  const std::lock_guard lock(mutex_);
  open_ = false;
}

std::unique_ptr<RunWriter> RequestedSaves::makeFolder() const {
  const std::time_t now = std::time(nullptr);
  std::tm local{};
  localtime_r(&now, &local);
  char time[sizeof "2026-12-25_16-43-55"] = {};
  std::strftime(time, sizeof time, "%Y-%m-%d_%H-%M-%S", &local);

  std::filesystem::path folder = runs_folder_ / time;
  std::error_code ignored;
  for (int n = 2; std::filesystem::exists(
           std::filesystem::symlink_status(folder, ignored));
       ++n) {
    folder = runs_folder_ / fmt::format("{}_{}", time, n);
  }
  return std::make_unique<RunWriter>(folder);
}

} // namespace mslam
