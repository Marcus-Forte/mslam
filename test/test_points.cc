#include "mslam/common/Points.hh"

#include <gtest/gtest.h>

#include <limits>

namespace {

TEST(Points, AMissIsAnExactOrigin) {
  EXPECT_TRUE(mslam::isMiss(mslam::Point{0.0F, 0.0F, 0.0F, 50.0F}));
  EXPECT_TRUE(mslam::isMiss(mslam::Point{-0.0F, 0.0F, -0.0F, 0.0F}));
  constexpr float tiny = std::numeric_limits<float>::denorm_min();
  EXPECT_FALSE(mslam::isMiss(mslam::Point{tiny, 0.0F, 0.0F, 0.0F}));
  EXPECT_FALSE(mslam::isMiss(mslam::Point{0.0F, tiny, 0.0F, 0.0F}));
  EXPECT_FALSE(mslam::isMiss(mslam::Point{0.0F, 0.0F, tiny, 0.0F}));
}

TEST(Points, SquaredRangeIgnoresTheIntensity) {
  EXPECT_EQ(mslam::squaredRange(mslam::Point{1.0F, -2.0F, 3.0F, 100.0F}),
            14.0F);
}

} // namespace
