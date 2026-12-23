#pragma once

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <mutex>
#include <optional>
#include <utility>

namespace mslam {

/// What a sensor callback does when its queue is full.
enum class SensorOverflow {
  /// Replace the oldest queued sample. For live sensors: the SLAM stays on the
  /// newest data and the sensor's thread is never held up.
  DropOldest,
  /// Wait until the loop has taken a sample. For a source that can be held
  /// back (a recording): nothing is lost and the source runs at the pace of
  /// the SLAM, so the result does not depend on timing.
  Block,
};

/**
 * @brief The bounded queue between a sensor callback and the SLAM loop.
 *
 * Thread-safe. push() follows the overflow policy; close() releases a push()
 * that is waiting for room.
 */
template <class T> class SensorQueue {
public:
  /// @param depth At most this many items wait; 0 counts as 1.
  SensorQueue(std::size_t depth, SensorOverflow overflow)
      : depth_(depth > 0 ? depth : 1), overflow_(overflow) {}

  /// Queues @p item. With SensorOverflow::DropOldest the oldest item makes room
  /// for it; with Block the call waits for room, and discards the item if the
  /// queue is closed.
  void push(T item) {
    std::unique_lock lock(mutex_);
    if (overflow_ == SensorOverflow::Block) {
      room_.wait(lock, [&] { return closed_ || items_.size() < depth_; });
      if (closed_) {
        return;
      }
    }
    items_.push_back(std::move(item));
    if (items_.size() > depth_) {
      items_.pop_front();
      ++dropped_;
    }
  }

  /// The oldest item, or std::nullopt if none waits.
  std::optional<T> pop() {
    std::optional<T> item;
    {
      std::lock_guard lock(mutex_);
      if (items_.empty()) {
        return std::nullopt;
      }
      item = std::move(items_.front());
      items_.pop_front();
    }
    if (overflow_ == SensorOverflow::Block) {
      room_.notify_all();
    }
    return item;
  }

  void close() {
    {
      std::lock_guard lock(mutex_);
      closed_ = true;
    }
    room_.notify_all();
  }

  /// Items pushed out of the queue before being taken, so far.
  std::size_t dropped() const {
    std::lock_guard lock(mutex_);
    return dropped_;
  }

private:
  const std::size_t depth_;
  const SensorOverflow overflow_;
  mutable std::mutex mutex_;
  /// Signalled when an item is taken or the queue is closed (Block only).
  std::condition_variable room_;
  std::deque<T> items_;
  std::size_t dropped_ = 0;
  bool closed_ = false;
};

} // namespace mslam
