#pragma once

// A log sink that holds every thread but the one that made it while the test
// holds `gate`: it stops a worker thread at its next log line, so that "the
// worker is behind" does not depend on timing.

#include <spdlog/details/null_mutex.h>
#include <spdlog/logger.h>
#include <spdlog/sinks/base_sink.h>

#include <memory>
#include <mutex>
#include <thread>

namespace test {

class GateSink final
    : public spdlog::sinks::base_sink<spdlog::details::null_mutex> {
public:
  std::mutex gate;

protected:
  void sink_it_(const spdlog::details::log_msg &) override {
    if (std::this_thread::get_id() != owner_) {
      const std::lock_guard lock(gate);
    }
  }
  void flush_() override {}

private:
  const std::thread::id owner_ = std::this_thread::get_id();
};

/// A logger at info level through @p sink.
inline std::shared_ptr<spdlog::logger>
gatedLogger(const std::shared_ptr<GateSink> &sink) {
  auto logger = std::make_shared<spdlog::logger>("gated", sink);
  logger->set_level(spdlog::level::info);
  return logger;
}

} // namespace test
