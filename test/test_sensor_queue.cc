#include "mslam/slam/SensorQueue.hh"

#include <gtest/gtest.h>

#include <thread>

namespace {

using mslam::SensorOverflow;
using mslam::SensorQueue;

TEST(SensorQueue, DropOldestKeepsTheNewestAndCountsTheDrops) {
  SensorQueue<int> queue(2, SensorOverflow::DropOldest);
  for (const int i : {1, 2, 3, 4}) {
    queue.push(i);
  }

  EXPECT_EQ(queue.dropped(), 2U);
  EXPECT_EQ(queue.pop(), 3);
  EXPECT_EQ(queue.pop(), 4);
  EXPECT_EQ(queue.pop(), std::nullopt);
}

TEST(SensorQueue, ADepthOfZeroHoldsOne) {
  SensorQueue<int> queue(0, SensorOverflow::DropOldest);
  queue.push(1);
  queue.push(2);

  EXPECT_EQ(queue.pop(), 2);
  EXPECT_EQ(queue.pop(), std::nullopt);
}

TEST(SensorQueue, BlockLosesNothing) {
  SensorQueue<int> queue(1, SensorOverflow::Block);
  std::thread source([&] {
    for (int i = 0; i < 100; ++i) {
      queue.push(i);
    }
  });

  int next = 0;
  while (next < 100) {
    if (const auto item = queue.pop()) {
      EXPECT_EQ(*item, next++);
    } else {
      std::this_thread::yield();
    }
  }
  source.join();
  EXPECT_EQ(queue.dropped(), 0U);
}

TEST(SensorQueue, CloseReleasesAWaitingPushAndDiscardsItsItem) {
  SensorQueue<int> queue(1, SensorOverflow::Block);
  queue.push(1);
  std::thread source([&] { queue.push(2); });

  queue.close();
  source.join();
  EXPECT_EQ(queue.pop(), 1);
  EXPECT_EQ(queue.pop(), std::nullopt);
}

} // namespace
