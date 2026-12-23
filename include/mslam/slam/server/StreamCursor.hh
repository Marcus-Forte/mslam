#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <span>
#include <vector>

/// The position of one client of a resumable stream (StreamMap,
/// StreamKeyframes) in a list that grows within an epoch and restarts at a new
/// one.
namespace mslam {

/// Items a cursor queues at most, so that the hold time of the list's lock does
/// not grow with the backlog.
inline constexpr std::size_t kMaxQueuedPerStream = 1024;

/// A first epoch: never 0 and different between server processes.
std::uint64_t initialEpoch();

/// The epoch after @p epoch: never 0.
inline std::uint64_t nextEpoch(std::uint64_t epoch) {
  return epoch + 1 == 0 ? 1 : epoch + 1;
}

/// `offset()` is the first item not yet sent; `pending()` holds the items from
/// there already copied out of the list. Not thread-safe: the methods that take
/// the list or its epoch must be called under the list's lock, the others need
/// no lock.
template <typename T> class StreamCursor {
public:
  /// Starts in @p epoch at offset 0, or where a returning client left off: at
  /// @p requested_offset (clamped to @p size) if it saw this very epoch.
  StreamCursor(std::uint64_t epoch, std::size_t size,
               std::uint64_t requested_epoch, std::uint64_t requested_offset)
      : epoch_(epoch),
        offset_(requested_epoch == epoch
                    ? std::min<std::uint64_t>(requested_offset, size)
                    : 0) {}

  std::uint64_t epoch() const { return epoch_; }
  std::uint64_t offset() const { return offset_; }
  std::span<const T> pending() const { return pending_; }

  /// Whether there is anything to do: a new epoch, queued items or items to
  /// queue.
  bool hasWork(std::uint64_t current_epoch, const std::vector<T> &items) const {
    return current_epoch != epoch_ || !pending_.empty() ||
           offset_ < items.size();
  }

  /// Moves to @p current_epoch, dropping the queue. True if it was a new one:
  /// the client is to be told before it gets any of its items.
  bool follow(std::uint64_t current_epoch) {
    if (current_epoch == epoch_) {
      return false;
    }
    epoch_ = current_epoch;
    offset_ = 0;
    pending_.clear();
    return true;
  }

  /// Fills the queue up to kMaxQueuedPerStream items of the current epoch.
  void topUp(const std::vector<T> &items) {
    const std::size_t next =
        std::min<std::size_t>(offset_ + pending_.size(), items.size());
    const std::size_t count = std::min(
        items.size() - next,
        kMaxQueuedPerStream - std::min(pending_.size(), kMaxQueuedPerStream));
    const auto first = items.begin() + static_cast<std::ptrdiff_t>(next);
    pending_.insert(pending_.end(), first,
                    first + static_cast<std::ptrdiff_t>(count));
  }

  /// The first @p count queued items are dealt with.
  void consume(std::size_t count) {
    pending_.erase(pending_.begin(),
                   pending_.begin() + static_cast<std::ptrdiff_t>(count));
    offset_ += count;
  }

private:
  std::uint64_t epoch_;
  std::uint64_t offset_;
  std::vector<T> pending_;
};

} // namespace mslam
