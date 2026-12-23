#include "mslam/map/ConsolidateClouds.hh"

#include <gtest/gtest.h>

namespace {

using Cloud = std::shared_ptr<const mslam::PointCloud>;

// Points numbered in x, from @p first.
Cloud numbered(int first, int count) {
  auto cloud = std::make_shared<mslam::PointCloud>();
  for (int i = 0; i < count; ++i) {
    cloud->push_back({static_cast<float>(first + i), 0.0F, 0.0F});
  }
  return cloud;
}

TEST(ConsolidateClouds, MergesRunsUpToTheLimitInOrder) {
  const std::vector<Cloud> clouds{numbered(0, 2), numbered(2, 2),
                                  numbered(4, 2), numbered(6, 1)};
  const auto out = mslam::consolidateClouds(clouds, 4);

  ASSERT_EQ(out.size(), 2U);
  EXPECT_EQ(out[0]->size(), 4U);
  EXPECT_EQ(out[1]->size(), 3U);
  int next = 0;
  for (const auto &cloud : out) {
    for (const auto &point : *cloud) {
      EXPECT_EQ(point.x, static_cast<float>(next++));
    }
  }
}

TEST(ConsolidateClouds, ALoneCloudIsNotCopiedAndEmptyOnesDropOut) {
  const std::vector<Cloud> clouds{nullptr, numbered(0, 0), numbered(0, 9),
                                  numbered(9, 1)};
  const auto out = mslam::consolidateClouds(clouds, 4);

  ASSERT_EQ(out.size(), 2U);
  EXPECT_EQ(out[0], clouds[2]); // larger than the limit: kept whole
  EXPECT_EQ(out[1], clouds[3]);
}

} // namespace
