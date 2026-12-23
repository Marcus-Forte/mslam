// The building blocks of the server's streams, without gRPC. The streams
// themselves are tested through a real server in test_slam_server.cc.

#include "mslam/slam/server/LatestValue.hh"
#include "mslam/slam/server/StreamCursor.hh"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <gtest/gtest.h>
#include <optional>
#include <thread>
#include <vector>

namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

// Far longer than any test waits when a notification arrives: a wait that
// takes this long lost its wake-up.
constexpr std::chrono::milliseconds k_long_poll = 10s;

TEST(LatestValue, NothingIsNewBeforeTheFirstPublish) {
  mslam::LatestValue<int> latest;
  const std::atomic<bool> stopping{false};
  std::uint64_t seen = 0;
  EXPECT_EQ(latest.waitNewer(seen, stopping, 1ms), std::nullopt);
  EXPECT_EQ(seen, 0U);
}

TEST(LatestValue, TheNewestWinsAndIsReadOnce) {
  mslam::LatestValue<int> latest;
  const std::atomic<bool> stopping{false};
  std::uint64_t seen = 0;
  latest.publish(1);
  latest.publish(2);
  latest.publish(3);
  EXPECT_EQ(latest.waitNewer(seen, stopping, 1ms), 3);
  EXPECT_EQ(latest.waitNewer(seen, stopping, 1ms), std::nullopt);
  latest.publish(4);
  EXPECT_EQ(latest.waitNewer(seen, stopping, 1ms), 4);
}

TEST(LatestValue, EveryReaderKeepsItsOwnVersion) {
  mslam::LatestValue<int> latest;
  const std::atomic<bool> stopping{false};
  std::uint64_t first = 0;
  std::uint64_t second = 0;
  latest.publish(7);
  EXPECT_EQ(latest.waitNewer(first, stopping, 1ms), 7);
  EXPECT_EQ(latest.waitNewer(second, stopping, 1ms), 7);
}

TEST(LatestValue, StopWakesTheWaiter) {
  mslam::LatestValue<int> latest;
  std::atomic<bool> stopping{false};
  std::optional<int> value = 0;
  const auto begin = Clock::now();
  std::thread waiter([&] {
    std::uint64_t seen = 0;
    value = latest.waitNewer(seen, stopping, k_long_poll);
  });
  std::this_thread::sleep_for(20ms);
  stopping.store(true);
  latest.wake();
  waiter.join();
  EXPECT_EQ(value, std::nullopt);
  EXPECT_LT(Clock::now() - begin, k_long_poll / 2);
}

TEST(LatestValue, AStoppedReaderGetsNoValue) {
  mslam::LatestValue<int> latest;
  const std::atomic<bool> stopping{true};
  std::uint64_t seen = 0;
  latest.publish(1);
  EXPECT_EQ(latest.waitNewer(seen, stopping, k_long_poll), std::nullopt);
}

TEST(LatestValue, NoWakeUpIsLostBetweenPublishAndWait) {
  // A ping-pong: the publisher sends the next value only when the reader has
  // the previous one, so each publish races the reader's next wait.
  mslam::LatestValue<int> latest;
  const std::atomic<bool> stopping{false};
  std::atomic<int> read{0};
  constexpr int n = 2000;
  const auto begin = Clock::now();
  std::thread reader([&] {
    std::uint64_t seen = 0;
    for (int expected = 1; expected <= n; ++expected) {
      const auto value = latest.waitNewer(seen, stopping, k_long_poll);
      EXPECT_EQ(value, expected);
      read.store(expected);
    }
  });
  for (int i = 1; i <= n; ++i) {
    latest.publish(i);
    while (read.load() < i) {
      std::this_thread::yield();
    }
  }
  reader.join();
  EXPECT_LT(Clock::now() - begin, k_long_poll / 2);
}

std::vector<int> itemsUpTo(std::size_t count) {
  std::vector<int> items(count);
  for (std::size_t i = 0; i < count; ++i) {
    items[i] = static_cast<int>(i);
  }
  return items;
}

TEST(StreamCursor, EpochsAreNeverZero) {
  EXPECT_NE(mslam::initialEpoch(), 0U);
  EXPECT_NE(mslam::initialEpoch(), mslam::initialEpoch());
  EXPECT_EQ(mslam::nextEpoch(1), 2U);
  EXPECT_EQ(mslam::nextEpoch(UINT64_MAX), 1U);
}

TEST(StreamCursor, ResumesOnlyInTheSameEpoch) {
  EXPECT_EQ(mslam::StreamCursor<int>(5, 10, 5, 4).offset(), 4U);
  EXPECT_EQ(mslam::StreamCursor<int>(5, 10, 6, 4).offset(), 0U);
  EXPECT_EQ(mslam::StreamCursor<int>(5, 10, 0, 4).offset(), 0U);
}

TEST(StreamCursor, AResumeOffsetPastTheEndIsClamped) {
  auto items = itemsUpTo(3);
  mslam::StreamCursor<int> cursor(5, items.size(), 5, 1000);
  EXPECT_EQ(cursor.offset(), 3U);
  EXPECT_FALSE(cursor.hasWork(5, items));
  cursor.topUp(items);
  EXPECT_TRUE(cursor.pending().empty());
  items.push_back(3);
  EXPECT_TRUE(cursor.hasWork(5, items));
  cursor.topUp(items);
  ASSERT_EQ(cursor.pending().size(), 1U);
  EXPECT_EQ(cursor.pending().front(), 3);
}

TEST(StreamCursor, TheQueueIsFilledInBoundedSlices) {
  const std::size_t slice = mslam::kMaxQueuedPerStream;
  const auto items = itemsUpTo(2 * slice + 10);
  mslam::StreamCursor<int> cursor(5, items.size(), 0, 0);
  cursor.topUp(items);
  ASSERT_EQ(cursor.pending().size(), slice);
  cursor.topUp(items); // full: nothing more
  ASSERT_EQ(cursor.pending().size(), slice);

  // What is consumed is replaced, from where the queue ends.
  cursor.consume(3);
  EXPECT_EQ(cursor.offset(), 3U);
  cursor.topUp(items);
  ASSERT_EQ(cursor.pending().size(), slice);
  EXPECT_EQ(cursor.pending().front(), 3);
  EXPECT_EQ(cursor.pending().back(), static_cast<int>(slice + 2));

  // Every item comes through once, in order.
  std::vector<int> taken{0, 1, 2};
  while (cursor.hasWork(5, items)) {
    cursor.topUp(items);
    EXPECT_LE(cursor.pending().size(), slice);
    taken.insert(taken.end(), cursor.pending().begin(), cursor.pending().end());
    cursor.consume(cursor.pending().size());
  }
  EXPECT_EQ(taken, items);
  EXPECT_EQ(cursor.offset(), items.size());
}

TEST(StreamCursor, ANewEpochDropsTheQueueAndRestarts) {
  auto items = itemsUpTo(8);
  mslam::StreamCursor<int> cursor(5, items.size(), 0, 0);
  cursor.topUp(items);
  cursor.consume(2);
  EXPECT_FALSE(cursor.follow(5));
  EXPECT_EQ(cursor.pending().size(), 6U);

  // The list restarted and is shorter than the cursor's position.
  const std::vector<int> fresh{100};
  EXPECT_TRUE(cursor.hasWork(6, fresh));
  EXPECT_TRUE(cursor.follow(6));
  EXPECT_EQ(cursor.epoch(), 6U);
  EXPECT_EQ(cursor.offset(), 0U);
  EXPECT_TRUE(cursor.pending().empty());
  cursor.topUp(fresh);
  ASSERT_EQ(cursor.pending().size(), 1U);
  EXPECT_EQ(cursor.pending().front(), 100);
}

} // namespace
