#pragma once

// A replay session fed with chunks as they arrive (ChunkFormat.hh). Times are
// seconds since the first record of the recording, so a caller never handles
// 64-bit nanosecond timestamps (a JavaScript number cannot hold them). Used by
// the browser API (web_api.cc) and tested natively.

#include "ChunkFormat.hh"
#include "Replayer.hh"

#include <cstdint>
#include <deque>
#include <filesystem>
#include <memory>
#include <optional>

namespace mslam::replay {

class WebSession {
public:
  /// Reads the configuration file (JsonConfig). Throws std::runtime_error when
  /// it is invalid.
  explicit WebSession(const std::filesystem::path &config_path);

  /// Queues one chunk (its bytes are copied in). Throws on a bad chunk header.
  void pushChunk(std::vector<std::uint8_t> bytes);
  /// No more chunks will come: the remaining scans are flushed when the queue
  /// runs dry.
  void endInput() noexcept { ended_ = true; }

  /// Processes the queued records whose time is <= until_s, stopping after
  /// `max_scans` scans (0 = no limit). A record that is not in yet is not
  /// waited for: the call returns and the next call continues. Returns the
  /// number of scans processed by this call. Throws on a corrupt chunk.
  std::uint64_t advance(double until_s, std::uint64_t max_scans);

  /// Time of a timestamp in seconds since the first record (0 before the first
  /// record is read).
  double secondsOf(std::uint64_t timestamp_ns) const noexcept;

  bool finished() const noexcept { return finished_; }
  bool hasBase() const noexcept { return base_ns_.has_value(); }
  Replayer &replayer() noexcept { return *replayer_; }
  const Replayer &replayer() const noexcept { return *replayer_; }

private:
  bool ensureNext();
  std::uint64_t untilNs(double until_s) const noexcept;

  std::shared_ptr<spdlog::logger> logger_;
  std::unique_ptr<Replayer> replayer_;
  std::deque<chunk::ChunkReader> chunks_;
  std::optional<flat::Record> next_; ///< the earliest record not yet pushed
  std::optional<std::uint64_t> base_ns_;
  bool ended_ = false;
  bool finished_ = false;
};

} // namespace mslam::replay
