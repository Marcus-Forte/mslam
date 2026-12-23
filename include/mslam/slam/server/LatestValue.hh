#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <grpcpp/grpcpp.h>
#include <mutex>
#include <optional>
#include <utility>

namespace mslam {

/// How often a waiting stream handler wakes by itself, to notice a cancelled
/// client.
inline constexpr std::chrono::milliseconds kStreamPollPeriod{100};

/// The latest value one writer published, for any number of readers that each
/// remember the version they saw. Values published between two reads are
/// skipped: a slow reader gets the newest. Thread-safe.
template <typename T> class LatestValue {
public:
  /// O(1) plus the move of @p value; never waits for a reader.
  void publish(T value) {
    std::scoped_lock lock(mutex_);
    value_ = std::move(value);
    ++version_;
    cv_.notify_all();
  }

  /// Makes every waiter look at its stop flag again. Set the flag first.
  void wake() {
    // Taking the mutex keeps the notification from falling between a waiter's
    // check of the flag and its going to sleep.
    {
      std::scoped_lock lock(mutex_);
    }
    cv_.notify_all();
  }

  /// Waits up to @p poll for a version other than @p seen (0: nothing seen
  /// yet). Returns the value and updates @p seen, or nullopt on a timeout or
  /// once @p stopping is set.
  std::optional<T>
  waitNewer(std::uint64_t &seen, const std::atomic<bool> &stopping,
            std::chrono::milliseconds poll = kStreamPollPeriod) const {
    std::unique_lock lock(mutex_);
    cv_.wait_for(lock, poll,
                 [&]() { return stopping.load() || version_ != seen; });
    if (stopping.load() || version_ == seen) {
      return std::nullopt;
    }
    seen = version_;
    return value_;
  }

private:
  mutable std::mutex mutex_;
  mutable std::condition_variable cv_;
  T value_{};
  std::uint64_t version_ = 0;
};

/// Serves a server-streaming RPC from @p latest until the client goes away or
/// @p stopping is set. @p convert makes the message of a value outside the
/// lock; nullopt sends nothing for it.
template <typename T, typename Message, typename Convert>
grpc::Status streamLatest(grpc::ServerContext &context,
                          grpc::ServerWriter<Message> &writer,
                          const LatestValue<T> &latest,
                          const std::atomic<bool> &stopping, Convert convert) {
  std::uint64_t seen = 0;
  while (!context.IsCancelled() && !stopping.load()) {
    const std::optional<T> value = latest.waitNewer(seen, stopping);
    if (!value) {
      continue;
    }
    const std::optional<Message> message = convert(*value);
    if (message && !writer.Write(*message)) {
      break;
    }
  }
  return grpc::Status::OK;
}

} // namespace mslam
