#include "WebSession.hh"

#include "mslam/config/JsonConfig.hh"

#include <spdlog/spdlog.h>

#include <cmath>
#include <limits>
#include <utility>

namespace mslam::replay {

namespace {

constexpr std::uint64_t kNoLimit = std::numeric_limits<std::uint64_t>::max();

std::uint64_t timestampOfRecord(const flat::Record &record) {
  return flat::timestampOf(record);
}

} // namespace

WebSession::WebSession(const std::filesystem::path &config_path)
    : logger_(spdlog::default_logger()) {
  logger_->set_level(spdlog::level::off);
  JsonConfig json_config(config_path);
  json_config.load();
  replayer_ = std::make_unique<Replayer>(json_config.getConfig(), logger_);
}

void WebSession::pushChunk(std::vector<std::uint8_t> bytes) {
  chunks_.emplace_back(std::move(bytes));
}

double WebSession::secondsOf(std::uint64_t timestamp_ns) const noexcept {
  if (!base_ns_) {
    return 0.0;
  }
  const std::uint64_t relative =
      timestamp_ns >= *base_ns_ ? timestamp_ns - *base_ns_ : 0;
  return static_cast<double>(relative) * 1e-9;
}

std::uint64_t WebSession::untilNs(double until_s) const noexcept {
  if (!std::isfinite(until_s) || until_s > 1e9) {
    return kNoLimit;
  }
  const double ns = std::max(0.0, until_s) * 1e9;
  const auto offset = static_cast<std::uint64_t>(ns);
  const std::uint64_t base = base_ns_.value_or(0);
  return offset > kNoLimit - base ? kNoLimit : base + offset;
}

bool WebSession::ensureNext() {
  if (next_) {
    return true;
  }
  while (!chunks_.empty()) {
    flat::Record record;
    if (chunks_.front().next(record)) {
      if (!base_ns_) {
        base_ns_ = timestampOfRecord(record);
      }
      next_ = std::move(record);
      return true;
    }
    chunks_.pop_front(); // exhausted
  }
  return false;
}

std::uint64_t WebSession::advance(double until_s, std::uint64_t max_scans) {
  std::uint64_t done = 0;
  while (ensureNext()) {
    if (timestampOfRecord(*next_) > untilNs(until_s)) {
      break;
    }
    const auto before = replayer_->scans();
    replayer_->push(std::move(*next_));
    next_.reset();
    done += replayer_->scans() - before;
    if (max_scans != 0 && done >= max_scans) {
      return done;
    }
  }
  if (ended_ && !finished_ && !ensureNext()) {
    const auto before = replayer_->scans();
    replayer_->finish();
    finished_ = true;
    done += replayer_->scans() - before;
  }
  return done;
}

} // namespace mslam::replay
