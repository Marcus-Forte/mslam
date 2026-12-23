#include "mslam/slam/StatusReport.hh"

#include <gtest/gtest.h>

namespace {

TEST(StatusReport, InMappingOnlyTheRequestHistoryMeansSomething) {
  mslam::LocalizationStatus status;
  status.mode = mslam::SlamMode::Localization;
  status.has_alignment = true;
  status.has_tracking_fit = true;
  status.map_points = 7;
  status.attempts = 2;
  mslam::recordRequest({3, mslam::RequestKind::SetMode, {}, {}}, status);

  mslam::describeLocalization(nullptr, {}, 3, status);

  EXPECT_EQ(status.mode, mslam::SlamMode::Mapping);
  EXPECT_EQ(status.episode_request_id, 3U);
  EXPECT_FALSE(status.has_alignment);
  EXPECT_FALSE(status.has_tracking_fit);
  EXPECT_EQ(status.map_points, 0U);
  EXPECT_EQ(status.attempts, 0);
  EXPECT_EQ(status.last_request.id, 3U);
  EXPECT_EQ(status.recent_requests.size(), 1U);
}

TEST(StatusReport, TheRecentListKeepsTheNewestRequestsOldestFirst) {
  mslam::LocalizationStatus status;
  const std::size_t kept = mslam::LocalizationStatus::kRecentRequests;
  for (std::uint64_t id = 1; id <= kept + 2; ++id) {
    mslam::recordRequest({id, mslam::RequestKind::SetPose, {}, {}}, status);
  }

  ASSERT_EQ(status.recent_requests.size(), kept);
  EXPECT_EQ(status.recent_requests.front().id, 3U);
  EXPECT_EQ(status.recent_requests.back().id, kept + 2);
  EXPECT_EQ(status.last_request.id, kept + 2);
}

} // namespace
