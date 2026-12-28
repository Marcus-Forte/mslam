#include "SyntheticScene.hh"

#include "mslam/map/LocalizationMap.hh"
#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/SensorInput.hh"
#include "mslam/slam/Slam.hh"
#include "mslam/slam/SlamOutput.hh"
#include "mslam/slam/SlamPipeline.hh"
#include "mslam/slam/SlamRunner.hh"
#include "mslam/slam/Transform.hh"
#include "mslam/slam/localization/InitialAligner.hh"
#include "mslam/slam/localization/Localizer.hh"
#include "mslam/slam/run/RunWriter.hh"

#include "msensor/bus/topic.hh"
#include <gtest/gtest.h>
#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <span>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <vector>

namespace {

using namespace std::chrono_literals;

std::shared_ptr<spdlog::logger> silentLogger() {
  auto logger = spdlog::default_logger();
  logger->set_level(spdlog::level::off);
  return logger;
}

mslam::SlamConfiguration testConfig() {
  mslam::SlamConfiguration config;
  config.with_imu = false;
  config.with_lidar = true;
  config.preprocessor.voxel_size = 0.1F;
  config.preprocessor.min_distance_to_center = 0.5F;
  config.preprocessor.downsample_filter = mslam::DownsampleFilter::VoxelHash;
  config.map_parameters.resolution = 0.1F;
  config.map_parameters.max_points_per_voxel = 5;
  config.parameters.reg_iterations = 3;
  config.parameters.opt_iterations = 3;
  config.parameters.max_correspondence_distance = 0.3F;
  return config;
}

// Records what the pipeline publishes. Thread-safe: the runner test reads it
// from the test thread while the SLAM thread writes.
class RecordingOutput final : public mslam::ISlamOutput {
public:
  void updatePose(const mslam::Pose3D &pose) override {
    std::lock_guard lock(mutex_);
    last_pose_ = pose;
    ++pose_updates_;
  }
  void updateTransformedScan(mslam::PointCloud scan) override {
    std::lock_guard lock(mutex_);
    last_scan_size_ = scan.size();
    if (!scan.empty()) {
      last_scan_first_ = scan.front();
    }
    ++scans_;
    events_.push_back(Event::Scan);
  }
  using mslam::ISlamOutput::updateMapIncrement;
  void updateMapIncrement(mslam::PointCloud increment) override {
    std::lock_guard lock(mutex_);
    last_increment_size_ = increment.size();
    ++increments_;
    increment_points_ += increment.size();
    increment_clouds_.push_back(std::move(increment));
    events_.push_back(Event::OwnedIncrement);
  }
  void updateMapIncrement(
      std::shared_ptr<const mslam::PointCloud> increment) override {
    std::lock_guard lock(mutex_);
    last_increment_size_ = increment->size();
    ++increments_;
    ++shared_increments_;
    increment_points_ += increment->size();
    increment_clouds_.push_back(*increment);
    events_.push_back(Event::SharedIncrement);
  }
  void updateGraphStatus(const mslam::GraphStatus &status) override {
    std::lock_guard lock(mutex_);
    last_graph_status_ = status;
    ++graph_status_updates_;
  }
  void updateMode(mslam::SlamMode mode) override {
    std::lock_guard lock(mutex_);
    modes_.push_back(mode);
  }
  void
  updateLocalizationStatus(const mslam::LocalizationStatus &status) override {
    std::lock_guard lock(mutex_);
    statuses_.push_back(status);
  }
  void updateTrust(const std::optional<mslam::PoseTrust> &trust) override {
    std::lock_guard lock(mutex_);
    trust_.push_back(trust);
  }
  void reset() override {
    std::lock_guard lock(mutex_);
    ++resets_;
    increments_at_last_clear_ = increment_clouds_.size();
    events_.push_back(Event::Reset);
  }

  void clearMap() override {
    std::lock_guard lock(mutex_);
    ++clear_maps_;
    increments_at_last_clear_ = increment_clouds_.size();
    if (clear_maps_ == 1) {
      increments_before_first_clear_ = increment_clouds_.size();
    }
    events_.push_back(Event::ClearMap);
  }
  void resetKeyframes() override {
    std::lock_guard lock(mutex_);
    ++keyframe_resets_;
    keyframe_ids_.clear();
    keyframe_clouds_.clear();
    keyframe_poses_.clear();
    last_pose_table_.clear();
    events_.push_back(Event::ResetKeyframes);
  }
  void addKeyframe(std::uint64_t id, const Eigen::Affine3d &pose,
                   std::shared_ptr<const mslam::PointCloud> cloud) override {
    std::lock_guard lock(mutex_);
    keyframe_ids_.push_back(id);
    keyframe_clouds_.push_back(std::move(cloud));
    keyframe_poses_.push_back(pose);
    last_keyframe_pose_ = pose;
    events_.push_back(Event::AddKeyframe);
  }
  void updateKeyframePoses(std::uint64_t graph_version,
                           std::span<const Eigen::Affine3d> poses) override {
    std::lock_guard lock(mutex_);
    pose_table_versions_.push_back(graph_version);
    last_pose_table_.assign(poses.begin(), poses.end());
    events_.push_back(Event::UpdateKeyframePoses);
  }

  enum class Event {
    Scan,
    OwnedIncrement,
    SharedIncrement,
    Reset,
    ClearMap,
    AddKeyframe,
    UpdateKeyframePoses,
    ResetKeyframes
  };

  /// Polls until @p predicate holds (called with the lock held), up to 10 s.
  /// (Polling rather than a condition variable: the thread sanitizer runtime
  /// of the dev container's toolchain crashes in condition_variable waits.)
  template <class Predicate> bool waitFor(Predicate predicate) {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (std::chrono::steady_clock::now() < deadline) {
      {
        std::lock_guard lock(mutex_);
        if (predicate(*this)) {
          return true;
        }
      }
      std::this_thread::sleep_for(1ms);
    }
    return false;
  }

  std::mutex mutex_;
  mslam::Pose3D last_pose_ = mslam::Pose3D::Zero();
  std::size_t last_scan_size_ = 0;
  std::size_t last_increment_size_ = 0;
  int pose_updates_ = 0;
  int scans_ = 0;
  int increments_ = 0;
  int resets_ = 0;
  int shared_increments_ = 0;
  std::size_t increment_points_ = 0; ///< points in all increments, in total
  std::vector<mslam::PointCloud> increment_clouds_; ///< ... and their content
  std::size_t increments_before_first_clear_ = static_cast<std::size_t>(-1);
  int clear_maps_ = 0;
  /// Where the map the viewers hold starts in increment_clouds_.
  std::size_t increments_at_last_clear_ = 0;
  int keyframe_resets_ = 0;                 ///< resetKeyframes() calls
  std::vector<std::uint64_t> keyframe_ids_; ///< since the last resetKeyframes()
  std::vector<Eigen::Affine3d> keyframe_poses_; ///< their poses, same order
  std::vector<std::shared_ptr<const mslam::PointCloud>> keyframe_clouds_;
  Eigen::Affine3d last_keyframe_pose_ = Eigen::Affine3d::Identity();
  std::vector<std::uint64_t> pose_table_versions_;
  std::vector<Eigen::Affine3d> last_pose_table_;
  int graph_status_updates_ = 0;
  mslam::GraphStatus last_graph_status_;
  mslam::Point last_scan_first_;
  std::vector<Event> events_;
  std::vector<mslam::SlamMode> modes_; ///< every updateMode() call, in order
  /// every updateLocalizationStatus() call, in order
  std::vector<mslam::LocalizationStatus> statuses_;
  /// every updateTrust() call, in order
  std::vector<std::optional<mslam::PoseTrust>> trust_;
};

std::shared_ptr<mslam::VoxelHashMap>
makeMap(const mslam::MapParameters &parameters) {
  auto map = std::make_shared<mslam::VoxelHashMap>(
      parameters.resolution, parameters.max_points_per_voxel);
  map->setNumAdjacentVoxelSearch(parameters.search_radius);
  return map;
}

struct Fixture {
  explicit Fixture(mslam::SlamConfiguration config = testConfig())
      : config(config), map(makeMap(config.map_parameters)),
        slam(silentLogger(), config, map),
        pipeline(slam, config, silentLogger(), output) {}

  mslam::SlamConfiguration config;
  std::shared_ptr<mslam::VoxelHashMap> map;
  mslam::Slam slam;
  RecordingOutput output;
  mslam::SlamPipeline pipeline;
};

mslam::Scan roomScan(std::uint64_t sequence = 0) {
  mslam::Scan scan;
  scan.header.timestamp = 1'000'000'000ULL + sequence * 100'000'000ULL;
  scan.header.sequence_number = sequence;
  scan.points = test::sampleRoom(400.0F, 1);
  return scan;
}

TEST(SlamPipeline, AMappingStartTellsTheOutputItsModeExactlyOnce) {
  Fixture f;
  ASSERT_EQ(f.output.modes_.size(), 1U);
  EXPECT_EQ(f.output.modes_.front(), mslam::SlamMode::Mapping);
  // Scans and a reset do not repeat it.
  const auto scan = roomScan();
  for (int i = 0; i < mslam::SlamPipeline::kInitScans + 2; ++i) {
    f.pipeline.processScan(scan, {});
  }
  f.pipeline.reset();
  EXPECT_EQ(f.output.modes_.size(), 1U);
}

TEST(SlamPipeline, ThePoseGraphStrategyAlsoReportsTheMappingMode) {
  auto config = testConfig();
  config.strategy = mslam::SlamStrategy::PoseGraph;
  config.pose_graph.synchronous = true;
  Fixture f(config);
  ASSERT_EQ(f.output.modes_.size(), 1U);
  EXPECT_EQ(f.output.modes_.front(), mslam::SlamMode::Mapping);
  EXPECT_EQ(f.output.graph_status_updates_, 1); // still pose graph only
}

TEST(SlamPipeline, FirstScansSeedTheMapAndAreConsumedWithoutRegistration) {
  Fixture f;
  const auto scan = roomScan();
  for (int i = 0; i < mslam::SlamPipeline::kInitScans; ++i) {
    f.pipeline.processScan(scan, {});
  }
  EXPECT_EQ(f.output.scans_, mslam::SlamPipeline::kInitScans);
  EXPECT_EQ(f.output.increments_, mslam::SlamPipeline::kInitScans);
  // The later init scans add nothing new: voxels are already full.
  EXPECT_GT(f.map->size(), 0U);
  EXPECT_EQ(f.pipeline.timings().update.count(), 0);
  EXPECT_EQ(f.pipeline.timings().scans,
            static_cast<std::size_t>(mslam::SlamPipeline::kInitScans));
}

TEST(SlamPipeline, SeedingIsTrueUntilTheLastSeedScanIsProcessed) {
  Fixture f;
  const auto scan = roomScan();
  for (int i = 0; i < mslam::SlamPipeline::kInitScans; ++i) {
    EXPECT_TRUE(f.pipeline.seeding()) << "scan " << i;
    f.pipeline.processScan(scan, {});
  }
  EXPECT_FALSE(f.pipeline.seeding()); // the next scan is registered
  f.pipeline.processScan(scan, {});
  EXPECT_FALSE(f.pipeline.seeding());
}

TEST(SlamPipeline, ScanAfterInitIsRegisteredAndStaysAtTheOrigin) {
  Fixture f;
  const auto scan = roomScan();
  for (int i = 0; i < mslam::SlamPipeline::kInitScans + 3; ++i) {
    f.pipeline.processScan(scan, {});
  }
  EXPECT_EQ(f.output.scans_, mslam::SlamPipeline::kInitScans + 3);
  EXPECT_GT(f.pipeline.timings().update.count(), 0);
  EXPECT_GT(f.pipeline.timings().preprocess.count(), 0);
  // Identical scans register to the identity.
  EXPECT_NEAR(f.output.last_pose_.head<3>().norm(), 0.0, 5e-3);
  EXPECT_NEAR(f.output.last_pose_.tail<3>().norm(), 0.0, 5e-3);
  EXPECT_GT(f.output.last_scan_size_, 100U);
}

// One updateTrust() per registered scan, none for the seed scans; a reset
// takes the trust away.
TEST(SlamPipeline, PublishesTheTrustOfEveryRegisteredScan) {
  Fixture f;
  for (int i = 0; i < mslam::SlamPipeline::kInitScans; ++i) {
    f.pipeline.processScan(roomScan(static_cast<std::uint64_t>(i)), {});
  }
  EXPECT_TRUE(f.output.trust_.empty());
  constexpr int kRegistered = 8;
  for (int i = 0; i < kRegistered; ++i) {
    f.pipeline.processScan(roomScan(static_cast<std::uint64_t>(
                               mslam::SlamPipeline::kInitScans + i)),
                           {});
  }
  ASSERT_EQ(f.output.trust_.size(), static_cast<std::size_t>(kRegistered));
  for (const auto &trust : f.output.trust_) {
    ASSERT_TRUE(trust.has_value());
    EXPECT_TRUE(std::isfinite(trust->position_sigma_m));
    EXPECT_TRUE(std::isfinite(trust->rotation_sigma_rad));
    EXPECT_FALSE(trust->poorly_constrained);
  }

  f.pipeline.reset();
  ASSERT_EQ(f.output.trust_.size(), static_cast<std::size_t>(kRegistered) + 1);
  EXPECT_FALSE(f.output.trust_.back().has_value());
  // The run's counters stay.
  EXPECT_EQ(f.pipeline.trustMonitor().summary().rfind("n=8 |", 0), 0U);
}

TEST(SlamPipeline, ImuSamplesArePredictedAndPublishThePose) {
  mslam::SlamConfiguration config = testConfig();
  config.with_imu = true;
  config.imu_acceleration_scale = 1.0;
  Fixture f(config);

  msensor::IMUData imu{};
  imu.az = 9.80665F;
  imu.header.timestamp = 1'000'000'000ULL;
  f.pipeline.processImu(imu);
  imu.header.timestamp = 1'005'000'000ULL;
  f.pipeline.processImu(imu);
  EXPECT_EQ(f.output.pose_updates_, 2);
  EXPECT_GE(f.pipeline.timings().predict.count(), 0);
}

TEST(SlamPipeline, ResetClearsMapPoseAndNotifiesTheOutput) {
  Fixture f;
  const auto scan = roomScan();
  for (int i = 0; i < mslam::SlamPipeline::kInitScans + 2; ++i) {
    f.pipeline.processScan(scan, {});
  }
  ASSERT_GT(f.map->size(), 0U);

  f.pipeline.reset();

  EXPECT_EQ(f.map->size(), 0U);
  EXPECT_EQ(f.output.resets_, 1);
  EXPECT_EQ(f.output.last_pose_, mslam::Pose3D::Zero());
  EXPECT_EQ(f.slam.getPose(), mslam::Pose3D::Zero());
}

// ---------------------------------------------------------------------------
// Pose-graph strategy.

mslam::SlamConfiguration poseGraphConfig() {
  mslam::SlamConfiguration config = testConfig();
  config.strategy = mslam::SlamStrategy::PoseGraph;
  auto &pg = config.pose_graph;
  pg.synchronous = true; // no thread: the test decides when things happen
  pg.keyframe_max_interval_s = 0.5; // a keyframe every 5 scans, standing still
  pg.loop_min_separation = 1;       // so that every keyframe sees the first
  pg.loop_search_radius = 2.0;
  return config;
}

// A different sampling of the same room each time, like consecutive scans.
mslam::Scan samplingScan(std::uint64_t sequence) {
  mslam::Scan scan = roomScan(sequence);
  scan.points = test::sampleRoom(400.0F, 1 + static_cast<unsigned>(sequence));
  return scan;
}

void feed(Fixture &f, int count, int first = 0) {
  for (int i = first; i < first + count; ++i) {
    f.pipeline.processScan(samplingScan(static_cast<std::uint64_t>(i)), {});
  }
}

TEST(SlamPipeline, OdometryStrategyRunsNoBackEndAndPublishesPlainly) {
  Fixture f;
  feed(f, mslam::SlamPipeline::kInitScans + 12);

  EXPECT_EQ(f.pipeline.backendResult(), nullptr);
  EXPECT_TRUE(f.pipeline.mapFromOdom().matrix().isIdentity(0.0));
  EXPECT_EQ(f.pipeline.timings().backend.count(), 0);
  EXPECT_EQ(f.pipeline.timings().map_resends, 0U);
  EXPECT_EQ(f.output.graph_status_updates_, 0);
  EXPECT_EQ(f.output.resets_, 0);
  EXPECT_EQ(f.output.clear_maps_, 0);
  EXPECT_TRUE(f.output.keyframe_ids_.empty());
  EXPECT_TRUE(f.output.pose_table_versions_.empty());
  // One increment per scan, as before; shared since the runtime switch keeps
  // the odometry strategy's increments (the server stores the same objects).
  EXPECT_EQ(f.output.shared_increments_, mslam::SlamPipeline::kInitScans + 12);
  EXPECT_EQ(f.output.increments_, mslam::SlamPipeline::kInitScans + 12);
  f.pipeline.finish(); // a no-op
  EXPECT_EQ(f.output.resets_, 0);
}

TEST(SlamPipeline, PoseGraphStrategyLeavesTheOdometryPoseAlone) {
  Fixture odometry;
  Fixture graph(poseGraphConfig());
  feed(odometry, mslam::SlamPipeline::kInitScans + 30);
  feed(graph, mslam::SlamPipeline::kInitScans + 30);
  ASSERT_NE(graph.pipeline.backendResult(), nullptr);
  // The estimator is the same computation in both strategies.
  EXPECT_EQ(graph.slam.getPose(), odometry.slam.getPose());
  EXPECT_GT(graph.pipeline.timings().backend.count(), 0);
}

TEST(SlamPipeline, PoseGraphStrategyPublishesInTheMapFrame) {
  Fixture odometry;
  Fixture graph(poseGraphConfig());
  const int scans = mslam::SlamPipeline::kInitScans + 30;
  feed(odometry, scans);
  feed(graph, scans);

  const auto result = graph.pipeline.backendResult();
  ASSERT_NE(result, nullptr);
  ASSERT_GT(result->stats.loop_edges, 0U);
  ASSERT_GT(result->map_version, 0U);
  const Eigen::Affine3d correction = graph.pipeline.mapFromOdom();
  // The loop edges move the map frame by a little: not the exact identity, and
  // the test would prove nothing if it were.
  ASSERT_FALSE(correction.matrix().isIdentity(0.0));
  EXPECT_LT(correction.translation().norm(), 0.05);

  // Published pose = T_map_odom * odom pose.
  const Eigen::Affine3d expected = correction * graph.slam.getTransform();
  const Eigen::Vector3d position(graph.output.last_pose_[0],
                                 graph.output.last_pose_[1],
                                 graph.output.last_pose_[2]);
  EXPECT_LT((position - expected.translation()).norm(), 1e-9);
  const Eigen::Matrix3d rotation = mslam::eulerToRotation(
      Eigen::Vector3d(graph.output.last_pose_[3], graph.output.last_pose_[4],
                      graph.output.last_pose_[5]));
  const Eigen::Matrix3d expected_rotation = expected.linear();
  EXPECT_LT((rotation - expected_rotation).norm(), 1e-9);

  // Published scan = T_map_odom * the odometry pipeline's (odom frame) scan;
  // both pipelines see the same scan with the same odom pose.
  const Eigen::Vector3d odom_point(odometry.output.last_scan_first_.x,
                                   odometry.output.last_scan_first_.y,
                                   odometry.output.last_scan_first_.z);
  const Eigen::Vector3d expected_point = correction * odom_point;
  EXPECT_NEAR(graph.output.last_scan_first_.x, expected_point.x(), 1e-4);
  EXPECT_NEAR(graph.output.last_scan_first_.y, expected_point.y(), 1e-4);
  EXPECT_NEAR(graph.output.last_scan_first_.z, expected_point.z(), 1e-4);

  // The trust is sensor-centred: the correction of the frame changes nothing.
  ASSERT_FALSE(graph.output.trust_.empty());
  EXPECT_EQ(graph.output.trust_.back()->position_sigma_m,
            odometry.output.trust_.back()->position_sigma_m);
  EXPECT_EQ(graph.output.trust_.back()->rotation_sigma_rad,
            odometry.output.trust_.back()->rotation_sigma_rad);

  EXPECT_EQ(graph.output.last_graph_status_.strategy,
            mslam::SlamStrategy::PoseGraph);
  EXPECT_GT(graph.output.last_graph_status_.graph_version, 0U);
  EXPECT_GT(graph.output.last_graph_status_.keyframes, 1U);
  EXPECT_GT(graph.output.last_graph_status_.loop_closures, 0U);
}

TEST(SlamPipeline, AMapVersionChangeResendsTheMapAsKeyframeChunks) {
  Fixture f(poseGraphConfig());
  std::uint64_t seen_version = 0;
  int resends = 0;
  for (int i = 0; i < mslam::SlamPipeline::kInitScans + 40; ++i) {
    const std::size_t events_before = f.output.events_.size();
    f.pipeline.processScan(samplingScan(static_cast<std::uint64_t>(i)), {});
    const auto result = f.pipeline.backendResult();
    // The scan applied the result of the scan before it (the back end runs
    // inline at the end of a scan), so look at how many resets this one saw.
    const auto begin =
        f.output.events_.begin() + static_cast<std::ptrdiff_t>(events_before);
    const auto resets = std::count(begin, f.output.events_.end(),
                                   RecordingOutput::Event::ClearMap);
    EXPECT_LE(resets, 1);
    if (resets == 1) {
      ++resends;
      // reset(), then only keyframe chunks (shared clouds, at least the first
      // keyframe's), then the scan's own events.
      auto it = std::find(begin, f.output.events_.end(),
                          RecordingOutput::Event::ClearMap);
      ++it;
      int chunks = 0;
      while (it != f.output.events_.end() &&
             *it == RecordingOutput::Event::SharedIncrement) {
        ++chunks;
        ++it;
      }
      EXPECT_GE(chunks, 1);
      // The open keyframe's owned voxels follow as one owned chunk when it
      // owns any (in a static room the earlier keyframes own them all), then
      // the scan's own publications (scan, increment).
      ASSERT_NE(it, f.output.events_.end());
      if (*it == RecordingOutput::Event::OwnedIncrement) {
        ++it;
      }
      // The keyframe outputs (new keyframes, the pose table) come with the
      // result, after the map.
      while (it != f.output.events_.end() &&
             (*it == RecordingOutput::Event::AddKeyframe ||
              *it == RecordingOutput::Event::UpdateKeyframePoses)) {
        ++it;
      }
      ASSERT_NE(it, f.output.events_.end());
      EXPECT_EQ(*it, RecordingOutput::Event::Scan);
    }
    if (result) {
      EXPECT_GE(result->map_version, seen_version);
      seen_version = result->map_version;
    }
  }
  EXPECT_GT(resends, 0);
  EXPECT_EQ(static_cast<std::size_t>(resends),
            f.pipeline.timings().map_resends);
  EXPECT_EQ(f.output.clear_maps_, resends);
  EXPECT_EQ(f.pipeline.backendResult()->map_version,
            static_cast<std::uint64_t>(
                f.pipeline.backendResult()->stats.optimizations));
}

TEST(SlamPipeline, FinishRendersTheWholeMapFromTheKeyframes) {
  Fixture f(poseGraphConfig());
  feed(f, mslam::SlamPipeline::kInitScans + 12);
  const int resets_before = f.output.clear_maps_;
  f.pipeline.finish();

  const auto result = f.pipeline.backendResult();
  ASSERT_NE(result, nullptr);
  EXPECT_EQ(f.output.clear_maps_, resets_before + 1);
  EXPECT_EQ(f.output.resets_, 0); // keyframes were never invalidated
  // After the last clearMap(): one chunk per keyframe, nothing else (the open
  // keyframe was sealed, so no mini map follows).
  const auto &events = f.output.events_;
  const auto last_clear = std::find(events.rbegin(), events.rend(),
                                    RecordingOutput::Event::ClearMap);
  ASSERT_NE(last_clear, events.rend());
  std::size_t chunks = 0;
  for (auto it = last_clear.base();
       it != events.end() && *it == RecordingOutput::Event::SharedIncrement;
       ++it) {
    ++chunks;
  }
  EXPECT_EQ(chunks, result->map_clouds.size());
}

TEST(SlamPipeline,
     KeyframesGoToTheOutputOnceAndPosesOnlyWhenOptimizationMovedThem) {
  Fixture f(poseGraphConfig());
  feed(f, mslam::SlamPipeline::kInitScans + 40);
  f.pipeline.finish();
  const auto result = f.pipeline.backendResult();
  ASSERT_GT(result->poses.size(), 3U);

  // Every keyframe exactly once, in order, as the very mini map of the result
  // (a shared pointer, not a copy).
  ASSERT_EQ(f.output.keyframe_ids_.size(), result->poses.size());
  for (std::size_t id = 0; id < result->poses.size(); ++id) {
    EXPECT_EQ(f.output.keyframe_ids_[id], id);
    EXPECT_EQ(f.output.keyframe_clouds_[id], result->mini_maps[id]);
    EXPECT_FALSE(f.output.keyframe_clouds_[id]->empty());
  }
  // Poses were given when optimizations moved the keyframes, never otherwise:
  // one table per map_version change, with strictly increasing versions, and
  // the last one holds the final poses.
  ASSERT_FALSE(f.output.pose_table_versions_.empty());
  EXPECT_LE(f.output.pose_table_versions_.size(), result->stats.optimizations);
  for (std::size_t i = 1; i < f.output.pose_table_versions_.size(); ++i) {
    EXPECT_GT(f.output.pose_table_versions_[i],
              f.output.pose_table_versions_[i - 1]);
  }
  ASSERT_EQ(f.output.last_pose_table_.size(), result->poses.size());
  for (std::size_t id = 0; id < result->poses.size(); ++id) {
    EXPECT_TRUE(f.output.last_pose_table_[id].matrix() ==
                result->poses[id].matrix());
  }

  // A keyframe is always added before a table that includes it.
  std::size_t added = 0;
  for (const auto event : f.output.events_) {
    if (event == RecordingOutput::Event::AddKeyframe) {
      ++added;
    }
  }
  EXPECT_EQ(added, result->poses.size());

  // reset() starts the keyframe ids over.
  f.pipeline.reset();
  EXPECT_EQ(f.output.resets_, 1);
  feed(f, mslam::SlamPipeline::kInitScans + 12);
}

// Distinct voxels of a set of clouds, at `voxel` metres.
std::size_t distinctVoxels(const std::vector<mslam::PointCloud> &clouds,
                           std::size_t count, float voxel) {
  std::set<std::array<int, 3>> voxels;
  for (std::size_t k = 0; k < count; ++k) {
    for (const auto &p : clouds[k]) {
      voxels.insert({static_cast<int>(std::floor(p.x / voxel)),
                     static_cast<int>(std::floor(p.y / voxel)),
                     static_cast<int>(std::floor(p.z / voxel))});
    }
  }
  return voxels.size();
}

TEST(SlamPipeline, OdometryIncrementsAreTheRegistrationMapsNotOwnedVoxels) {
  Fixture f;
  feed(f, mslam::SlamPipeline::kInitScans + 12);
  // One increment per scan, straight from the registration map: no ownership,
  // so the same place shows up again and again.
  EXPECT_EQ(f.output.increments_, mslam::SlamPipeline::kInitScans + 12);
  EXPECT_GT(f.output.increment_points_,
            distinctVoxels(f.output.increment_clouds_,
                           f.output.increment_clouds_.size(), 0.05F));
}

TEST(SlamPipeline, PoseGraphIncrementsAreTheNewlyOwnedVoxelsOnly) {
  Fixture f(poseGraphConfig());
  // Different samplings of one room: the registration map would accept new
  // points from every scan, the single-layer map only new voxels.
  feed(f, mslam::SlamPipeline::kInitScans + 3);

  // Up to the first re-send the published increments are in the odom frame
  // (T_map_odom is the identity until the first optimization).
  const auto &clouds = f.output.increment_clouds_;
  const std::size_t count =
      std::min(clouds.size(), f.output.increments_before_first_clear_);
  ASSERT_GE(count, 8U);
  std::size_t points = 0;
  for (std::size_t k = 0; k < count; ++k) {
    points += clouds[k].size();
  }
  // Every voxel exactly once over all the increments (0.05 m = the default
  // mini_map_voxel_size); the centroid of a voxel lies in the voxel.
  EXPECT_EQ(points, distinctVoxels(clouds, count, 0.05F));
  // Later scans see the same room: almost nothing is new after the first.
  EXPECT_GT(clouds.front().size(), 1000U);
  EXPECT_LT(clouds[count - 1].size(), clouds.front().size() / 4);
}

TEST(SlamPipeline, PoseGraphIncrementsKeepUpToNPointsPerOwnedVoxel) {
  auto config = poseGraphConfig();
  config.pose_graph.max_points_per_voxel = 3;
  Fixture f(config);
  feed(f, mslam::SlamPipeline::kInitScans + 3);

  const auto &clouds = f.output.increment_clouds_;
  const std::size_t count =
      std::min(clouds.size(), f.output.increments_before_first_clear_);
  ASSERT_GE(count, 8U);
  std::map<std::array<int, 3>, int> per_voxel;
  std::size_t points = 0;
  for (std::size_t k = 0; k < count; ++k) {
    for (const auto &p : clouds[k]) {
      ++per_voxel[{static_cast<int>(std::floor(p.x / 0.05F)),
                   static_cast<int>(std::floor(p.y / 0.05F)),
                   static_cast<int>(std::floor(p.z / 0.05F))}];
      ++points;
    }
  }
  int most = 0;
  for (const auto &entry : per_voxel) {
    most = std::max(most, entry.second);
  }
  EXPECT_LE(most, 3);
  // Different samplings of the room fill voxels beyond one point.
  EXPECT_GT(points, per_voxel.size());
}

TEST(SlamPipeline, TheSeedScansBecomeTheOriginKeyframe) {
  Fixture f(poseGraphConfig());
  feed(f, mslam::SlamPipeline::kInitScans);
  // Sealed by the last seed scan: in the graph, identity pose, the gauge.
  auto result = f.pipeline.backendResult();
  ASSERT_EQ(result->poses.size(), 1U);
  EXPECT_TRUE(result->poses[0].matrix().isIdentity(0.0));
  EXPECT_EQ(result->stats.keyframes, 1U);
  EXPECT_FALSE(result->mini_maps[0]->empty());

  // Published before the first registered scan is processed ...
  feed(f, 1, mslam::SlamPipeline::kInitScans);
  ASSERT_EQ(f.output.keyframe_ids_, std::vector<std::uint64_t>{0});
  EXPECT_EQ(f.output.last_graph_status_.keyframes, 1U);
  // ... once, not again later, and the next scan opened keyframe 1 (its time
  // is the first scan after the seeds), which is sealed after the interval.
  feed(f, 40, mslam::SlamPipeline::kInitScans + 1);
  f.pipeline.finish();
  result = f.pipeline.backendResult();
  ASSERT_GT(result->poses.size(), 3U);
  for (std::size_t id = 0; id < f.output.keyframe_ids_.size(); ++id) {
    EXPECT_EQ(f.output.keyframe_ids_[id], id);
  }
  EXPECT_EQ(result->stamps_ns[0], roomScan(0).header.timestamp);
  EXPECT_EQ(result->stamps_ns[1],
            roomScan(mslam::SlamPipeline::kInitScans).header.timestamp);
  // The origin owns the seed scans' voxels: the room's 28800 voxels of 5 cm,
  // all of them hit by ten random samplings.
  EXPECT_GT(result->mini_maps[0]->size(), 20000U);
}

TEST(SlamPipeline, TheOriginKeyframeIsPublishedOnceWithTheWorkerToo) {
  auto config = poseGraphConfig();
  config.pose_graph.synchronous = false;
  Fixture f(config);
  feed(f, mslam::SlamPipeline::kInitScans + 1);
  // The worker may or may not be done with the origin yet.
  feed(f, 30, mslam::SlamPipeline::kInitScans + 1);
  f.pipeline.finish();
  const auto result = f.pipeline.backendResult();
  ASSERT_GT(result->poses.size(), 1U);
  ASSERT_EQ(f.output.keyframe_ids_.size(), result->poses.size());
  for (std::size_t id = 0; id < result->poses.size(); ++id) {
    EXPECT_EQ(f.output.keyframe_ids_[id], id); // 0 once, then 1, 2, ...
  }
  EXPECT_TRUE(result->poses[0].matrix().isIdentity(0.0));
}

TEST(SlamPipeline, ResetAlsoResetsTheBackEnd) {
  Fixture f(poseGraphConfig());
  feed(f, mslam::SlamPipeline::kInitScans + 20);
  const auto before = f.pipeline.backendResult();
  ASSERT_GT(before->poses.size(), 1U);
  ASSERT_FALSE(f.pipeline.mapFromOdom().matrix().isIdentity(0.0));

  f.pipeline.reset();

  const auto after = f.pipeline.backendResult();
  EXPECT_TRUE(after->poses.empty());
  EXPECT_GT(after->graph_version, before->graph_version);
  EXPECT_TRUE(f.pipeline.mapFromOdom().matrix().isIdentity(0.0));
  EXPECT_EQ(f.output.last_graph_status_.keyframes, 0U);
  EXPECT_EQ(f.output.last_pose_, mslam::Pose3D::Zero());
}

// Without the interval trigger (the default) nothing but the sensor moving
// would seal the first keyframe after a reset: the viewers draw only sealed
// keyframes, so a still sensor showed no map at all.
mslam::SlamConfiguration stillPoseGraphConfig() {
  auto config = poseGraphConfig();
  config.pose_graph.keyframe_max_interval_s = 0.0;
  return config;
}

TEST(SlamPipeline, AfterAResetAStillSensorGetsANewOriginKeyframe) {
  constexpr int kInit = mslam::SlamPipeline::kInitScans;
  Fixture f(stillPoseGraphConfig());
  feed(f, kInit + 3);
  f.pipeline.reset();
  f.output.keyframe_ids_.clear();
  f.output.keyframe_clouds_.clear();

  const int first = kInit + 3;
  feed(f, kInit, first);
  // Sealed by the last of these scans, published by the next one.
  ASSERT_EQ(f.pipeline.backendResult()->poses.size(), 1U);
  EXPECT_TRUE(f.output.keyframe_ids_.empty());
  feed(f, 1, first + kInit);
  ASSERT_EQ(f.output.keyframe_ids_, std::vector<std::uint64_t>{0});
  EXPECT_FALSE(f.output.keyframe_clouds_[0]->empty());
  EXPECT_EQ(f.output.last_graph_status_.keyframes, 1U);
  // The scan that completed the origin keyframe is still in it.
  const auto &records = f.pipeline.scanRecords();
  ASSERT_EQ(records.size(), static_cast<std::size_t>(kInit) + 1);
  EXPECT_EQ(records[kInit - 1].keyframe_id, 0);
  EXPECT_EQ(records[kInit].keyframe_id, 1);

  // Once: standing still adds no other keyframe.
  feed(f, 3 * kInit, first + kInit + 1);
  EXPECT_EQ(f.output.keyframe_ids_, std::vector<std::uint64_t>{0});
  EXPECT_EQ(f.pipeline.backendResult()->poses.size(), 1U);
}

TEST(SlamPipeline, AfterAResetTheOriginKeyframeComesFromTheWorkerToo) {
  constexpr int kInit = mslam::SlamPipeline::kInitScans;
  auto config = stillPoseGraphConfig();
  config.pose_graph.synchronous = false;
  Fixture f(config);
  feed(f, kInit + 3);
  f.pipeline.reset(); // drains the worker
  f.output.keyframe_ids_.clear();
  f.output.keyframe_clouds_.clear();

  const int first = kInit + 3;
  feed(f, 2 * kInit, first);
  f.pipeline.finish();
  const auto result = f.pipeline.backendResult();
  // The new origin and the keyframe finish() sealed, each published once.
  ASSERT_EQ(result->poses.size(), 2U);
  ASSERT_EQ(f.output.keyframe_ids_, (std::vector<std::uint64_t>{0, 1}));
  EXPECT_FALSE(f.output.keyframe_clouds_[0]->empty());
  EXPECT_EQ(result->stamps_ns[0], roomScan(first).header.timestamp);
  EXPECT_EQ(result->stamps_ns[1], roomScan(first + kInit).header.timestamp);
}

TEST(SlamPipeline, AResetWhileSeedingSealsTheOriginKeyframeOnlyOnce) {
  constexpr int kInit = mslam::SlamPipeline::kInitScans;
  Fixture f(stillPoseGraphConfig());
  feed(f, 4);
  f.pipeline.reset();
  // The remaining seed scans, whose last one seals keyframe 0 ...
  feed(f, kInit - 4, 4);
  ASSERT_EQ(f.pipeline.backendResult()->poses.size(), 1U);
  // ... and nothing is sealed again, kInitScans after the reset or later.
  feed(f, 3 * kInit, kInit);
  EXPECT_EQ(f.pipeline.backendResult()->poses.size(), 1U);
  EXPECT_EQ(f.output.keyframe_ids_, std::vector<std::uint64_t>{0});
}

TEST(SlamPipeline, AfterAResetThePoseGraphLeavesTheOdometryPoseAlone) {
  constexpr int kInit = mslam::SlamPipeline::kInitScans;
  Fixture odometry;
  Fixture graph(stillPoseGraphConfig());
  feed(odometry, kInit + 3);
  feed(graph, kInit + 3);
  odometry.pipeline.reset();
  graph.pipeline.reset();
  for (int i = kInit + 3; i < 4 * kInit; ++i) {
    feed(odometry, 1, i);
    feed(graph, 1, i);
    ASSERT_TRUE(odometry.slam.getPose() == graph.slam.getPose()) << i;
  }
}

// ---------------------------------------------------------------------------
// Scan records (the trajectory export).

TEST(SlamPipelineRecords, OdometryKeepsOneRecordPerScanWithTheRecordedPose) {
  Fixture f;
  const int scans = mslam::SlamPipeline::kInitScans + 12;
  feed(f, scans);

  const auto &records = f.pipeline.scanRecords();
  ASSERT_EQ(records.size(), static_cast<std::size_t>(scans));
  for (int i = 0; i < scans; ++i) {
    const auto &record = records[static_cast<std::size_t>(i)];
    const bool seed = i < mslam::SlamPipeline::kInitScans;
    EXPECT_EQ(record.seed, seed) << i;
    EXPECT_EQ(record.keyframe_id, -1) << i;
    EXPECT_EQ(record.stamp_ns,
              static_cast<std::int64_t>(
                  samplingScan(static_cast<std::uint64_t>(i)).header.timestamp))
        << i; // no per-point timing: the header's time
    if (seed) {
      EXPECT_TRUE(record.T_odom_scan.matrix().isIdentity(0.0)) << i;
    }
  }
  // The last record is the estimator's pose, and the odometry rows are the
  // recorded poses unchanged.
  EXPECT_EQ(records.back().T_odom_scan.matrix(),
            f.slam.getTransform().matrix());
  const auto rows = mslam::resolveTrajectory(records, nullptr);
  ASSERT_EQ(rows.size(), records.size());
  for (std::size_t i = 0; i < rows.size(); ++i) {
    EXPECT_EQ(rows[i].pose.matrix(), records[i].T_odom_scan.matrix());
    EXPECT_EQ(rows[i].stamp_ns, records[i].stamp_ns);
  }
  // Registered scans moved a little (random samplings): not all identity.
  EXPECT_FALSE(records.back().T_odom_scan.matrix().isIdentity(0.0));
}

TEST(SlamPipelineRecords, TheStampIsTheScansLastPointWhenItHasTiming) {
  auto config = testConfig();
  config.preprocessor.points_per_second = 100000;
  Fixture f(config);
  feed(f, mslam::SlamPipeline::kInitScans + 2);
  const auto &records = f.pipeline.scanRecords();
  ASSERT_EQ(records.size(), 12U);
  for (std::size_t i = 0; i < records.size(); ++i) {
    const auto scan = samplingScan(i);
    const auto expected =
        static_cast<std::int64_t>(scan.header.timestamp) +
        std::llround(static_cast<double>(scan.points.size() - 1) * 1e9 /
                     100000.0);
    EXPECT_EQ(records[i].stamp_ns, expected) << i;
  }
}

TEST(SlamPipelineRecords, PoseGraphRecordsTheKeyframeOfEachScan) {
  Fixture f(poseGraphConfig());
  const int scans = mslam::SlamPipeline::kInitScans + 40;
  feed(f, scans);
  f.pipeline.finish();

  const auto &records = f.pipeline.scanRecords();
  ASSERT_EQ(records.size(), static_cast<std::size_t>(scans));
  const auto result = f.pipeline.backendResult();
  ASSERT_GT(result->poses.size(), 3U);
  ASSERT_EQ(result->poses_odom.size(), result->poses.size());

  // The seed scans, the 10th included, are keyframe 0; the first registered
  // scan opens keyframe 1.
  for (int i = 0; i < mslam::SlamPipeline::kInitScans; ++i) {
    EXPECT_TRUE(records[static_cast<std::size_t>(i)].seed) << i;
    EXPECT_EQ(records[static_cast<std::size_t>(i)].keyframe_id, 0) << i;
  }
  EXPECT_FALSE(records[mslam::SlamPipeline::kInitScans].seed);
  EXPECT_EQ(records[mslam::SlamPipeline::kInitScans].keyframe_id, 1);

  // Each scan's time lies in the span of its keyframe: from the time of the
  // scan that opened it up to the opening of the next one.
  for (std::size_t i = 0; i < records.size(); ++i) {
    const auto k = static_cast<std::size_t>(records[i].keyframe_id);
    ASSERT_LT(k, result->stamps_ns.size()) << i;
    EXPECT_GE(records[i].stamp_ns, result->stamps_ns[k]) << i;
    if (k + 1 < result->stamps_ns.size()) {
      EXPECT_LT(records[i].stamp_ns, result->stamps_ns[k + 1]) << i;
    }
    if (i > 0) {
      EXPECT_GE(records[i].keyframe_id, records[i - 1].keyframe_id) << i;
    }
  }
  // The scan that opened a keyframe is at that keyframe's odom pose.
  for (std::size_t k = 1; k < result->poses.size(); ++k) {
    const auto first = std::find_if(
        records.begin(), records.end(), [k](const mslam::ScanRecord &r) {
          return r.keyframe_id == static_cast<std::int64_t>(k);
        });
    ASSERT_NE(first, records.end()) << k;
    EXPECT_EQ(first->T_odom_scan.matrix(), result->poses_odom[k].matrix());
  }
}

TEST(SlamPipelineRecords, TheLastRowIsTheMapPoseOnceAnOptimizationRan) {
  Fixture f(poseGraphConfig());
  feed(f, mslam::SlamPipeline::kInitScans + 40);
  f.pipeline.finish();
  const auto result = f.pipeline.backendResult();
  ASSERT_GT(result->map_version, 0U);

  const auto rows =
      mslam::resolveTrajectory(f.pipeline.scanRecords(), result.get());
  const Eigen::Affine3d map = f.pipeline.mapFromOdom() * f.slam.getTransform();
  EXPECT_EQ(rows.back().pose.matrix(), map.matrix());
  // The seed rows are keyframe 0, the gauge.
  EXPECT_TRUE(rows.front().pose.matrix().isIdentity(0.0));
}

TEST(SlamPipelineRecords,
     ScansOfAKeyframeNotInTheResultYetUseTheLatestCorrection) {
  Fixture f(poseGraphConfig());
  feed(f, mslam::SlamPipeline::kInitScans + 7); // no finish(): keyframe open
  const auto result = f.pipeline.backendResult();
  const auto &records = f.pipeline.scanRecords();
  ASSERT_LT(result->poses.size(),
            static_cast<std::size_t>(records.back().keyframe_id) + 1);
  const auto rows = mslam::resolveTrajectory(records, result.get());
  EXPECT_EQ(rows.back().pose.matrix(),
            (result->T_map_odom * records.back().T_odom_scan).matrix());
}

TEST(SlamPipelineRecords, ResetClearsTheRecords) {
  for (const bool pose_graph : {false, true}) {
    SCOPED_TRACE(pose_graph);
    Fixture f(pose_graph ? poseGraphConfig() : testConfig());
    feed(f, mslam::SlamPipeline::kInitScans + 12);
    ASSERT_EQ(f.pipeline.scanRecords().size(), 22U);

    f.pipeline.reset();
    EXPECT_TRUE(f.pipeline.scanRecords().empty());

    // No seed scans after a reset: the first scan opens keyframe 0.
    feed(f, 2, 100);
    ASSERT_EQ(f.pipeline.scanRecords().size(), 2U);
    EXPECT_FALSE(f.pipeline.scanRecords()[0].seed);
    EXPECT_EQ(f.pipeline.scanRecords()[0].keyframe_id, pose_graph ? 0 : -1);
  }
}

TEST(SlamPipelineRecords, WithoutTheLidarOnlyTheSeedScansAreRecorded) {
  mslam::SlamConfiguration config = testConfig();
  config.with_lidar = false;
  Fixture f(config);
  feed(f, mslam::SlamPipeline::kInitScans + 3);
  EXPECT_EQ(f.pipeline.scanRecords().size(),
            static_cast<std::size_t>(mslam::SlamPipeline::kInitScans));
}

TEST(SlamPipelineRecords, SynchronousAndWorkerModeResolveToTheSameRows) {
  auto worker_config = poseGraphConfig();
  worker_config.pose_graph.synchronous = false;
  Fixture synchronous(poseGraphConfig());
  Fixture worker(worker_config);
  const int scans = mslam::SlamPipeline::kInitScans + 40;
  feed(synchronous, scans);
  feed(worker, scans);
  synchronous.pipeline.finish();
  worker.pipeline.finish();

  const auto a =
      mslam::resolveTrajectory(synchronous.pipeline.scanRecords(),
                               synchronous.pipeline.backendResult().get());
  const auto b = mslam::resolveTrajectory(
      worker.pipeline.scanRecords(), worker.pipeline.backendResult().get());
  ASSERT_EQ(a.size(), b.size());
  ASSERT_EQ(a.size(), static_cast<std::size_t>(scans));
  for (std::size_t i = 0; i < a.size(); ++i) {
    EXPECT_EQ(a[i].stamp_ns, b[i].stamp_ns) << i;
    EXPECT_EQ(a[i].pose.matrix(), b[i].pose.matrix()) << i;
    EXPECT_EQ(synchronous.pipeline.scanRecords()[i].keyframe_id,
              worker.pipeline.scanRecords()[i].keyframe_id)
        << i;
  }
}

TEST(SlamPipeline, LidarDisabledOnlyConsumesInitScans) {
  mslam::SlamConfiguration config = testConfig();
  config.with_lidar = false;
  Fixture f(config);
  const auto scan = roomScan();
  for (int i = 0; i < mslam::SlamPipeline::kInitScans + 3; ++i) {
    f.pipeline.processScan(scan, {});
  }
  EXPECT_EQ(f.output.scans_, mslam::SlamPipeline::kInitScans);
}

// ---------------------------------------------------------------------------
// IMU / scan synchronisation

constexpr std::uint64_t kScanPeriodNs = 100'000'000ULL;
constexpr std::uint64_t kImuPeriodNs = 5'000'000ULL;
constexpr std::uint64_t kScanBaseNs = 1'000'000'000ULL;

/// A room scan lasting exactly one scan period at the configured point rate.
mslam::Scan timedRoomScan(int index) {
  mslam::Scan scan = roomScan();
  scan.header.timestamp =
      kScanBaseNs + static_cast<std::uint64_t>(index) * kScanPeriodNs;
  scan.header.sequence_number = static_cast<std::uint64_t>(index);
  return scan;
}

mslam::SlamConfiguration imuConfig() {
  mslam::SlamConfiguration config = testConfig();
  config.with_imu = true;
  config.imu_acceleration_scale = 1.0;
  // The room scan spans exactly 100 ms at this rate.
  const auto points = roomScan().points.size();
  config.preprocessor.points_per_second =
      static_cast<unsigned int>((points - 1) * 10);
  return config;
}

msensor::IMUData stationaryImu(std::uint64_t timestamp_ns) {
  msensor::IMUData imu{};
  imu.az = 9.80665F;
  imu.header.timestamp = timestamp_ns;
  return imu;
}

// IMU samples every 5 ms, 2 ms off the scan boundaries so every scan end
// falls inside an interval, and delivered a whole scan late (as when the IMU
// stream lags the LiDAR): each scan must still be given the samples of its own
// window, and every interval of the IMU time must be integrated exactly once.
TEST(SlamPipeline, EachScanIntegratesExactlyTheImuTimeOfItsWindow) {
  Fixture f(imuConfig());
  constexpr int kScans = mslam::SlamPipeline::kInitScans + 12;
  const std::uint64_t imu_offset = 2'000'000ULL;

  std::uint64_t next_imu = kScanBaseNs - 50'000'000ULL + imu_offset;
  std::vector<double> integrated; // after each real scan
  for (int i = 0; i < kScans; ++i) {
    const auto scan = timedRoomScan(i);
    // The IMU stream is ahead of the scan by the time the scan is processed
    // (the scan waits for coverage), but never delivers beyond it by much.
    const std::uint64_t t_end = scan.header.timestamp + kScanPeriodNs;
    while (next_imu <= t_end + 3 * kImuPeriodNs) {
      f.pipeline.pushImu(stationaryImu(next_imu));
      next_imu += kImuPeriodNs;
    }
    ASSERT_TRUE(f.pipeline.imuCovers(scan)) << i;
    f.pipeline.processSyncedScan(scan);
    if (i >= mslam::SlamPipeline::kInitScans) {
      integrated.push_back(f.slam.registrationStats().preintegrated_seconds);
    }
  }

  const auto &stats = f.slam.registrationStats();
  EXPECT_EQ(stats.lidar_only_scans, 0U);
  EXPECT_EQ(stats.imu_scans, 12U);
  // After the first real scan (the init scans reset the IMU clock on
  // purpose) every scan integrates exactly one scan period: nothing lost at the
  // scan boundary, nothing from the next window.
  for (std::size_t i = 1; i < integrated.size(); ++i) {
    EXPECT_NEAR(integrated[i] - integrated[i - 1], 0.1, 1e-9) << i;
  }
  EXPECT_EQ(f.pipeline.syncStats().scans_uncovered, 0U);
  EXPECT_EQ(f.pipeline.syncStats().splits, static_cast<std::size_t>(kScans));
}

// A stream whose gyro changes from sample to sample, so ImuToLidar's
// tangential term is not zero.
msensor::IMUData wobblingImu(std::uint64_t timestamp_ns, int k) {
  msensor::IMUData imu = stationaryImu(timestamp_ns);
  imu.ax = static_cast<float>(0.3 * std::sin(0.7 * k));
  imu.gx = static_cast<float>(0.05 * std::sin(0.3 * k));
  imu.gz = static_cast<float>(0.2 * std::cos(0.5 * k));
  return imu;
}

// With imu_extrinsic the pipeline converts each pushed sample exactly as an
// ImuToLidar of the same extrinsic does, and a reset forgets the previous
// sample (the first one after it has no tangential term). Without the key,
// the samples are not converted.
TEST(SlamPipelineImuExtrinsic, ConvertsEverySampleAsImuToLidarDoes) {
  mslam::ImuExtrinsic extrinsic;
  extrinsic.translation = {0.05, -0.02, 0.1};
  extrinsic.rotation = {0.1, -0.05, 0.3};
  mslam::SlamConfiguration with_extrinsic = imuConfig();
  with_extrinsic.imu_extrinsic = extrinsic;
  Fixture converted_inside(with_extrinsic);
  Fixture converted_outside(imuConfig());
  Fixture raw(imuConfig());
  mslam::ImuToLidar converter(extrinsic, imuConfig().imu_acceleration_scale);

  int k = 0;
  std::uint64_t next_imu = kScanBaseNs - 50'000'000ULL + 2'000'000ULL;
  const auto run = [&](int first, int last) {
    for (int i = first; i < last; ++i) {
      const auto scan = timedRoomScan(i);
      const std::uint64_t t_end = scan.header.timestamp + kScanPeriodNs;
      while (next_imu <= t_end + 3 * kImuPeriodNs) {
        const msensor::IMUData sample = wobblingImu(next_imu, k++);
        converted_inside.pipeline.pushImu(sample);
        converted_outside.pipeline.pushImu(converter.convert(sample));
        raw.pipeline.pushImu(sample);
        next_imu += kImuPeriodNs;
      }
      ASSERT_TRUE(converted_inside.pipeline.imuCovers(scan)) << i;
      ASSERT_TRUE(converted_outside.pipeline.imuCovers(scan)) << i;
      ASSERT_TRUE(raw.pipeline.imuCovers(scan)) << i;
      converted_inside.pipeline.processSyncedScan(scan);
      converted_outside.pipeline.processSyncedScan(scan);
      raw.pipeline.processSyncedScan(scan);
      EXPECT_TRUE(converted_inside.slam.getPose() ==
                  converted_outside.slam.getPose())
          << i;
    }
  };
  constexpr int kInit = mslam::SlamPipeline::kInitScans;
  run(0, kInit + 4);
  converted_inside.pipeline.reset();
  converted_outside.pipeline.reset();
  raw.pipeline.reset();
  converter.reset();
  run(kInit + 4, kInit + 8);

  EXPECT_GE(converted_inside.slam.registrationStats().imu_scans, 4U);
  EXPECT_FALSE(converted_inside.slam.getPose() == raw.slam.getPose());
}

// The same IMU samples with the scans out of step used to be grouped by
// arrival; by timestamp, a scan whose samples have not all arrived is held.
TEST(SlamPipeline, ScanIsNotCoveredUntilTheImuReachesItsEnd) {
  Fixture f(imuConfig());
  const auto scan = timedRoomScan(0);
  EXPECT_FALSE(f.pipeline.imuCovers(scan));
  for (std::uint64_t t = kScanBaseNs; t < kScanBaseNs + kScanPeriodNs;
       t += kImuPeriodNs) {
    f.pipeline.pushImu(stationaryImu(t));
  }
  EXPECT_FALSE(f.pipeline.imuCovers(scan)); // last sample is 5 ms short
  f.pipeline.pushImu(stationaryImu(kScanBaseNs + kScanPeriodNs));
  EXPECT_TRUE(f.pipeline.imuCovers(scan));
}

TEST(SlamPipeline, WithoutImuEveryScanIsCoveredAndRegistersLidarOnly) {
  Fixture f;                                      // with_imu = false
  f.pipeline.pushImu(stationaryImu(kScanBaseNs)); // ignored
  const auto scan = timedRoomScan(0);
  EXPECT_TRUE(f.pipeline.imuCovers(scan));
  for (int i = 0; i < mslam::SlamPipeline::kInitScans + 2; ++i) {
    f.pipeline.processSyncedScan(timedRoomScan(i));
  }
  EXPECT_EQ(f.slam.registrationStats().imu_scans, 0U);
  EXPECT_EQ(f.slam.registrationStats().lidar_only_scans, 2U);
  EXPECT_EQ(f.pipeline.syncStats().scans, 0U);
}

TEST(SlamPipeline, WithoutPerPointTimingScansAreNeverHeld) {
  mslam::SlamConfiguration config = imuConfig();
  config.preprocessor.points_per_second = 0;
  Fixture f(config);
  const auto scan = timedRoomScan(0);
  EXPECT_TRUE(f.pipeline.imuCovers(scan)); // no scan end to wait for
  // Everything queued goes with the scan (the arrival grouping).
  for (int i = 0; i < 20; ++i) {
    f.pipeline.pushImu(stationaryImu(kScanBaseNs + i * kImuPeriodNs));
  }
  f.pipeline.processSyncedScan(scan);
  EXPECT_EQ(f.pipeline.syncStats().splits, 0U);
  EXPECT_EQ(f.pipeline.syncStats().scans, 1U);
}

// ---------------------------------------------------------------------------
// Translation deskew (preprocessor.deskew_translation)

mslam::SlamConfiguration translatingConfig() {
  mslam::SlamConfiguration config = imuConfig();
  config.preprocessor.deskew = true;
  config.preprocessor.deskew_translation = true;
  return config;
}

// A stream with a constant specific force along x on top of gravity, so that
// the prediction has a velocity that changes from sample to sample.
msensor::IMUData acceleratingImu(std::uint64_t timestamp_ns) {
  msensor::IMUData imu = stationaryImu(timestamp_ns);
  imu.ax = 1.0F;
  imu.gz = 0.5F;
  return imu;
}

// Drives scans through the low-level API, so that the state of the prediction
// (after the window and before the registration) can be read.
struct LowLevelDriver {
  explicit LowLevelDriver(Fixture &fixture) : f(fixture) {}

  /// The samples of scan @p index: every 5 ms from its start to its end.
  static std::vector<msensor::IMUData> window(int index) {
    std::vector<msensor::IMUData> samples;
    for (std::uint64_t dt = 0; dt <= kScanPeriodNs; dt += kImuPeriodNs) {
      samples.push_back(acceleratingImu(
          kScanBaseNs + static_cast<std::uint64_t>(index) * kScanPeriodNs +
          dt));
    }
    return samples;
  }

  /// Predicts through the scan's window (its first sample is the previous
  /// scan's last one, already integrated) and processes the scan. Returns the
  /// state the prediction left, as read just before the registration.
  mslam::SlamState scan(int index, bool with_imu = true) {
    const auto samples = window(index);
    if (with_imu) {
      for (std::size_t k = (index == first_with_imu ? 0 : 1);
           k < samples.size(); ++k) {
        f.pipeline.processImu(samples[k]);
      }
    }
    const mslam::SlamState predicted = f.slam.state();
    f.pipeline.processScan(timedRoomScan(index),
                           with_imu ? samples
                                    : std::vector<msensor::IMUData>{});
    return predicted;
  }

  Fixture &f;
  int first_with_imu = mslam::SlamPipeline::kInitScans;
};

TEST(SlamPipelineDeskew, TheMotionIsTheStatesBodyFrameVelocityAndGyroBias) {
  Fixture f(translatingConfig());
  LowLevelDriver driver(f);
  for (int i = 0; i < mslam::SlamPipeline::kInitScans; ++i) {
    f.pipeline.processScan(timedRoomScan(i), {});
  }

  // First scan after the seed scans: the velocity is not an estimate yet.
  const auto first_state = driver.scan(mslam::SlamPipeline::kInitScans);
  const auto &first = f.pipeline.lastDeskewMotion();
  EXPECT_FALSE(first.translate);
  EXPECT_EQ(first.gyro_bias, first_state.gyro_bias);
  EXPECT_EQ(f.pipeline.preprocessStats().scans_rotation_only, 1U);
  EXPECT_EQ(f.pipeline.preprocessStats().scans_translated, 0U);
  ASSERT_EQ(f.slam.registrationStats().imu_scans, 1U);

  // The next ones: the prediction at the scan end, rotated into the body frame.
  double largest_speed = 0.0;
  for (int i = mslam::SlamPipeline::kInitScans + 1;
       i < mslam::SlamPipeline::kInitScans + 6; ++i) {
    const auto predicted = driver.scan(i);
    const auto &motion = f.pipeline.lastDeskewMotion();
    EXPECT_TRUE(motion.translate) << i;
    const Eigen::Vector3d expected =
        mslam::eulerToRotation(predicted.rotation).transpose() *
        predicted.velocity;
    EXPECT_LT((motion.velocity_end_body - expected).norm(), 1e-12) << i;
    EXPECT_EQ(motion.gyro_bias, predicted.gyro_bias) << i;
    largest_speed = std::max(largest_speed, expected.norm());
  }
  EXPECT_GT(largest_speed, 0.01); // the velocity was really not zero
  EXPECT_EQ(f.pipeline.preprocessStats().scans_translated, 5U);
  EXPECT_EQ(f.pipeline.preprocessStats().scans_rotation_only, 1U);
  EXPECT_EQ(f.pipeline.preprocessStats().velocity_clamps, 0U);
  EXPECT_EQ(f.slam.registrationStats().lidar_only_scans, 0U);
}

TEST(SlamPipelineDeskew, ItDoesNotTranslateAfterAResetOrALidarOnlyScan) {
  Fixture f(translatingConfig());
  LowLevelDriver driver(f);
  for (int i = 0; i < mslam::SlamPipeline::kInitScans; ++i) {
    f.pipeline.processScan(timedRoomScan(i), {});
  }
  int next = mslam::SlamPipeline::kInitScans;
  driver.scan(next++);
  driver.scan(next++);
  EXPECT_TRUE(f.pipeline.lastDeskewMotion().translate);

  // A scan without IMU samples registers LiDAR-only and zeroes the velocity:
  // the next scan has nothing to translate with, even though it has samples.
  driver.scan(next++, /*with_imu=*/false);
  EXPECT_EQ(f.slam.registrationStats().lidar_only_scans, 1U);
  driver.first_with_imu = next;
  driver.scan(next++);
  EXPECT_FALSE(f.pipeline.lastDeskewMotion().translate);
  EXPECT_EQ(f.slam.registrationStats().lidar_only_scans, 1U);
  // ... and the one after it does again.
  driver.scan(next++);
  EXPECT_TRUE(f.pipeline.lastDeskewMotion().translate);

  // A reset forgets the velocity as well.
  f.pipeline.reset();
  driver.first_with_imu = next;
  driver.scan(next++);
  EXPECT_FALSE(f.pipeline.lastDeskewMotion().translate);
  driver.scan(next++);
  EXPECT_TRUE(f.pipeline.lastDeskewMotion().translate);
}

TEST(SlamPipelineDeskew, ItNeverTranslatesWithTheSwitchOff) {
  mslam::SlamConfiguration config = translatingConfig();
  config.preprocessor.deskew_translation = false;
  Fixture f(config);
  LowLevelDriver driver(f);
  for (int i = 0; i < mslam::SlamPipeline::kInitScans; ++i) {
    f.pipeline.processScan(timedRoomScan(i), {});
  }
  for (int i = 0; i < 4; ++i) {
    driver.scan(mslam::SlamPipeline::kInitScans + i);
  }
  EXPECT_FALSE(f.pipeline.lastDeskewMotion().translate);
  EXPECT_EQ(f.pipeline.preprocessStats().points_selected, 0U);
  EXPECT_EQ(f.pipeline.preprocessStats().scans_translated, 0U);
}

TEST(SlamPipelineDeskew, TheSyncedPathRunsTheTranslationToo) {
  Fixture f(translatingConfig());
  constexpr int kScans = mslam::SlamPipeline::kInitScans + 6;
  std::uint64_t next_imu = kScanBaseNs;
  for (int i = 0; i < kScans; ++i) {
    const auto scan = timedRoomScan(i);
    const std::uint64_t t_end = scan.header.timestamp + kScanPeriodNs;
    while (next_imu <= t_end + 3 * kImuPeriodNs) {
      f.pipeline.pushImu(acceleratingImu(next_imu));
      next_imu += kImuPeriodNs;
    }
    ASSERT_TRUE(f.pipeline.imuCovers(scan));
    f.pipeline.processSyncedScan(scan);
  }
  EXPECT_EQ(f.slam.registrationStats().imu_scans, 6U);
  EXPECT_EQ(f.pipeline.preprocessStats().scans_translated, 5U);
  EXPECT_EQ(f.pipeline.preprocessStats().scans_rotation_only, 1U);
  EXPECT_EQ(f.pipeline.preprocessStats().scans_deskew_without_imu, 0U);
  EXPECT_GT(f.pipeline.preprocessStats().points_deskewed, 0U);
}

TEST(SlamPipelineDeskew, ASensorWithoutImuWarnsOnceAtStartup) {
  std::ostringstream out;
  auto logger = std::make_shared<spdlog::logger>(
      "deskew-startup", std::make_shared<spdlog::sinks::ostream_sink_mt>(out));
  logger->set_level(spdlog::level::info);

  mslam::SlamConfiguration config = testConfig(); // IMU off
  config.preprocessor.deskew = true;
  config.preprocessor.points_per_second = 200000;
  auto map = makeMap(config.map_parameters);
  mslam::Slam slam(logger, config, map);
  RecordingOutput output;
  mslam::SlamPipeline pipeline(slam, config, logger, output);
  logger->flush();
  const std::string at_start = out.str();
  EXPECT_NE(at_start.find("deskew is on but the IMU is off"), std::string::npos)
      << at_start;

  // Scans afterwards count, and do not log it again.
  for (int i = 0; i < mslam::SlamPipeline::kInitScans + 3; ++i) {
    pipeline.processScan(timedRoomScan(i), {});
  }
  logger->flush();
  const std::string text = out.str();
  EXPECT_EQ(text.find("deskew is on but the IMU is off"),
            text.rfind("deskew is on but the IMU is off"));
  EXPECT_EQ(pipeline.preprocessStats().scans_deskew_without_imu, 3U);
}

TEST(SlamPipelineDeskew, RegistrationLeavesAFitForEveryScan) {
  Fixture f;
  const auto scan = roomScan();
  for (int i = 0; i < mslam::SlamPipeline::kInitScans + 3; ++i) {
    f.pipeline.processScan(scan, {});
  }
  const auto &stats = f.slam.registrationStats();
  EXPECT_TRUE(f.slam.lastFit().valid);
  EXPECT_EQ(stats.fit_scans, 3U);
  // The same scan against its own points: a perfect fit.
  EXPECT_LT(stats.meanFinalRmsMm(), 5.0);
  EXPECT_GT(stats.meanMatchedFraction(), 0.5);
}

// ---------------------------------------------------------------------------
// SlamRunner

class FakeSensors final : public msensor::ILidar, public msensor::IImu {
public:
  void init() override {}
  void startSampling() override {}
  void stopSampling() override {}
  void setScanCallback(ScanCallback callback) override {
    std::lock_guard lock(mutex_);
    scan_callback_ = std::move(callback);
  }
  void setImuCallback(ImuCallback callback) override {
    std::lock_guard lock(mutex_);
    imu_callback_ = std::move(callback);
  }

  bool hasScanCallback() {
    std::lock_guard lock(mutex_);
    return static_cast<bool>(scan_callback_);
  }

  void pushScan(mslam::Scan scan) {
    std::lock_guard lock(mutex_);
    if (scan_callback_) {
      scan_callback_(std::move(scan));
    }
  }

  void pushImu(const msensor::IMUData &imu) {
    std::lock_guard lock(mutex_);
    if (imu_callback_) {
      imu_callback_(imu);
    }
  }

private:
  std::mutex mutex_;
  ScanCallback scan_callback_;
  ImuCallback imu_callback_;
};

class RunnerFixture : public ::testing::Test {
protected:
  RunnerFixture() = default;
  explicit RunnerFixture(mslam::SlamConfiguration config)
      : f(std::move(config)) {}

  void SetUp() override {
    sensors = std::make_shared<FakeSensors>();
    runner = std::make_unique<mslam::SlamRunner>(f.pipeline, sensors, sensors,
                                                 f.config, silentLogger());
    thread = std::thread([this] { runner->run(stop); });
    // run() registers its callbacks first thing.
    while (!sensors->hasScanCallback()) {
      std::this_thread::sleep_for(1ms);
    }
  }

  void TearDown() override {
    stop.store(true);
    if (thread.joinable()) {
      thread.join();
    }
  }

  /// The runner keeps only the newest scan, so feed one at a time.
  void feedAndWait(int expected_scans) {
    sensors->pushScan(roomScan());
    ASSERT_TRUE(f.output.waitFor(
        [&](const RecordingOutput &o) { return o.scans_ >= expected_scans; }));
  }

  Fixture f;
  std::shared_ptr<FakeSensors> sensors;
  std::unique_ptr<mslam::SlamRunner> runner;
  std::atomic<bool> stop{false};
  std::thread thread;
};

class ImuRunnerFixture : public RunnerFixture {
protected:
  ImuRunnerFixture() : RunnerFixture(imuConfig()) {}

  void pushImuUpTo(std::uint64_t end_ns) {
    for (; next_imu_ <= end_ns; next_imu_ += kImuPeriodNs) {
      sensors->pushImu(stationaryImu(next_imu_));
    }
  }

  std::uint64_t next_imu_ = kScanBaseNs;
};

// A scan that arrives before its IMU samples is held, not processed with
// whatever happens to be queued; it is released as soon as the IMU reaches its
// end.
TEST_F(ImuRunnerFixture, ScanWaitsForItsImuSamples) {
  const auto scan = timedRoomScan(0);
  sensors->pushScan(scan);
  pushImuUpTo(scan.header.timestamp + kScanPeriodNs - kImuPeriodNs);
  std::this_thread::sleep_for(20ms); // well inside kMaxImuWait
  EXPECT_EQ(f.output.scans_, 0);

  pushImuUpTo(scan.header.timestamp + kScanPeriodNs + kImuPeriodNs);
  ASSERT_TRUE(
      f.output.waitFor([](const RecordingOutput &o) { return o.scans_ == 1; }));
  EXPECT_EQ(runner->imuWaitTimeouts(), 0U);
  EXPECT_EQ(f.pipeline.syncStats().scans_uncovered, 0U);
}

// A stalled IMU stream cannot block the scans forever: after kMaxImuWait the
// scan is processed with what has arrived.
TEST_F(ImuRunnerFixture, BoundedWaitExpiresWhenTheImuStalls) {
  const auto scan = timedRoomScan(0);
  const auto start = std::chrono::steady_clock::now();
  sensors->pushScan(scan);
  ASSERT_TRUE(
      f.output.waitFor([](const RecordingOutput &o) { return o.scans_ == 1; }));
  const auto waited = std::chrono::steady_clock::now() - start;

  EXPECT_GE(waited, mslam::kMaxImuWait);
  EXPECT_EQ(runner->imuWaitTimeouts(), 1U);
  EXPECT_EQ(f.pipeline.syncStats().scans_uncovered, 1U);
}

// A scan that is waiting does not stop the following ones from being processed
// once its window is complete, and they keep their order.
TEST_F(ImuRunnerFixture, ScansAreProcessedInOrderOnceCovered) {
  pushImuUpTo(kScanBaseNs + 4 * kScanPeriodNs);
  for (int i = 0; i < 3; ++i) {
    sensors->pushScan(timedRoomScan(i));
    ASSERT_TRUE(f.output.waitFor(
        [i](const RecordingOutput &o) { return o.scans_ == i + 1; }));
  }
  EXPECT_EQ(runner->imuWaitTimeouts(), 0U);
  EXPECT_EQ(f.pipeline.syncStats().scans, 3U);
}

TEST_F(RunnerFixture, ProcessesScansAndStopsWhenAsked) {
  for (int i = 1; i <= 3; ++i) {
    feedAndWait(i);
  }
  EXPECT_TRUE(runner->isRunning());
  EXPECT_GT(f.map->size(), 0U);

  stop.store(true);
  thread.join();
  // run() unregistered its callbacks on exit.
  EXPECT_FALSE(sensors->hasScanCallback());
}

TEST_F(RunnerFixture, ResetIsAppliedByTheLoopBetweenScans) {
  feedAndWait(1);
  feedAndWait(2);
  ASSERT_GT(f.map->size(), 0U);

  runner->requestReset();
  ASSERT_TRUE(f.output.waitFor(
      [](const RecordingOutput &o) { return o.resets_ == 1; }));

  // The loop is stopped after a reset, and the state is cleared.
  EXPECT_FALSE(runner->isRunning());
  EXPECT_EQ(f.map->size(), 0U);
  EXPECT_EQ(f.output.last_pose_, mslam::Pose3D::Zero());

  // Scans are ignored while stopped...
  sensors->pushScan(roomScan());
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(f.output.scans_, 2);

  // ...and processing resumes on start.
  runner->startProcessing();
  ASSERT_TRUE(
      f.output.waitFor([](const RecordingOutput &o) { return o.scans_ >= 3; }));
  EXPECT_GT(f.map->size(), 0U);
}

TEST_F(RunnerFixture, StopAndStartControlProcessing) {
  feedAndWait(1);
  runner->stopProcessing();
  EXPECT_FALSE(runner->isRunning());
  sensors->pushScan(roomScan());
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(f.output.scans_, 1);
  runner->startProcessing();
  ASSERT_TRUE(
      f.output.waitFor([](const RecordingOutput &o) { return o.scans_ >= 2; }));
}

// Concurrent reset requests while scans are being processed must neither
// crash nor deadlock; the interesting check is under a thread sanitizer.
TEST_F(RunnerFixture, ResetRequestsRaceFreelyWithScanProcessing) {
  std::atomic<bool> feeding{true};
  std::thread feeder([&] {
    while (feeding.load()) {
      sensors->pushScan(roomScan());
      std::this_thread::sleep_for(1ms);
    }
  });
  for (int i = 0; i < 20; ++i) {
    runner->requestReset();
    std::this_thread::sleep_for(3ms);
    runner->startProcessing();
    std::this_thread::sleep_for(3ms);
  }
  feeding.store(false);
  feeder.join();
  runner->requestReset();
  ASSERT_TRUE(f.output.waitFor(
      [](const RecordingOutput &o) { return o.resets_ >= 1; }));
  // After the last reset is applied the state is empty.
  EXPECT_FALSE(runner->isRunning());
}

// Scans the sensor input had to replace are counted, so the runner can log
// them.
TEST(SensorInput, CountsScansReplacedInTheQueue) {
  auto sensors = std::make_shared<FakeSensors>();
  mslam::SensorInput input(sensors, sensors, true, true);
  EXPECT_EQ(input.droppedScans(), 0U);

  sensors->pushScan(timedRoomScan(0));
  sensors->pushScan(timedRoomScan(1)); // replaces scan 0
  sensors->pushScan(timedRoomScan(2)); // replaces scan 1
  EXPECT_EQ(input.droppedScans(), 2U);

  const auto scan = input.nextScan(); // the newest one is kept
  ASSERT_TRUE(scan);
  EXPECT_EQ(scan->header.sequence_number, 2U);
  EXPECT_EQ(input.nextScan(), nullptr);
}

// With SensorOverflow::Block a full queue holds the sensor's thread back
// instead of replacing a scan: nothing is dropped and every scan comes out in
// order.
TEST(SensorInput, BlockingInputHoldsTheSourceBackAndDropsNothing) {
  auto sensors = std::make_shared<FakeSensors>();
  mslam::SensorInput input(sensors, sensors, true, true,
                           {.overflow = mslam::SensorOverflow::Block});

  constexpr std::uint32_t kScans = 50;
  std::atomic<std::uint32_t> pushed{0};
  std::thread source([&] {
    for (std::uint32_t i = 0; i < kScans; ++i) {
      sensors->pushScan(timedRoomScan(i));
      pushed.store(i + 1);
    }
  });

  // The queue holds one scan, so the source gets one scan in and then waits in
  // its second push: it cannot run ahead of the consumer.
  while (pushed.load() < 1) {
    std::this_thread::sleep_for(1ms);
  }
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(pushed.load(), 1U);

  for (std::uint32_t expected = 0; expected < kScans;) {
    if (const auto scan = input.nextScan()) {
      ASSERT_EQ(scan->header.sequence_number, expected);
      ++expected;
    } else {
      std::this_thread::yield();
    }
  }
  source.join();
  EXPECT_EQ(input.droppedScans(), 0U);
  EXPECT_EQ(input.nextScan(), nullptr);
}

// The IMU queue blocks the same way at its own depth.
TEST(SensorInput, BlockingInputHoldsImuSamplesToo) {
  auto sensors = std::make_shared<FakeSensors>();
  mslam::SensorInput input(
      sensors, sensors, true, true,
      {.max_queued_imus = 4, .overflow = mslam::SensorOverflow::Block});

  constexpr std::uint64_t kSamples = 40;
  std::thread source([&] {
    for (std::uint64_t i = 0; i < kSamples; ++i) {
      sensors->pushImu(stationaryImu(kScanBaseNs + i));
    }
  });

  for (std::uint64_t expected = 0; expected < kSamples;) {
    if (const auto imu = input.nextImu()) {
      ASSERT_EQ(imu->header.timestamp, kScanBaseNs + expected);
      ++expected;
    } else {
      std::this_thread::yield();
    }
  }
  source.join();
  EXPECT_FALSE(input.nextImu().has_value());
}

// Destroying the input releases a source that is waiting for room, so a
// blocked recording never deadlocks shutdown.
TEST(SensorInput, DestructionReleasesABlockedSource) {
  auto sensors = std::make_shared<FakeSensors>();
  auto input = std::make_unique<mslam::SensorInput>(
      sensors, sensors, true, true,
      mslam::SensorInputOptions{.overflow = mslam::SensorOverflow::Block});

  std::atomic<int> returned{0};
  // FakeSensors holds its mutex while it calls back, like msensor's
  // CallbackSlot: the destructor's unregistration waits for the callback.
  std::thread source([&] {
    sensors->pushScan(timedRoomScan(0));
    returned.store(1);
    sensors->pushScan(timedRoomScan(1)); // waits: the queue is full
    returned.store(2);
  });
  while (returned.load() < 1) {
    std::this_thread::sleep_for(1ms);
  }
  std::this_thread::sleep_for(20ms);
  ASSERT_EQ(returned.load(), 1);

  input.reset(); // must not hang
  source.join();
  EXPECT_EQ(returned.load(), 2);
  EXPECT_FALSE(sensors->hasScanCallback());
}

// A depth of 0 is raised to 1, and the default policy still replaces.
TEST(SensorInput, DefaultPolicyStillReplacesTheOldestScan) {
  auto sensors = std::make_shared<FakeSensors>();
  mslam::SensorInput input(sensors, sensors, true, true,
                           {.max_queued_scans = 0});
  sensors->pushScan(timedRoomScan(0));
  sensors->pushScan(timedRoomScan(1));
  EXPECT_EQ(input.droppedScans(), 1U);
  const auto scan = input.nextScan();
  ASSERT_TRUE(scan);
  EXPECT_EQ(scan->header.sequence_number, 1U);
}

// --- localization start ----------------------------------------------------
//
// The pipeline with a LocalizationStart and a scripted aligner, on the room the
// map is made of: scans are the map's own points, so a tracked scan fits.

struct AlignerScript {
  std::deque<mslam::InitialAlignment> results; // consumed in order
  mslam::InitialAlignment fallback;            // then this one, forever
  std::size_t calls = 0;
};

class ScriptedAligner final : public mslam::IInitialAligner {
public:
  explicit ScriptedAligner(std::shared_ptr<AlignerScript> script)
      : script_(std::move(script)) {}
  mslam::InitialAlignment align(const mslam::IMap &,
                                const mslam::VoxelHashMap &,
                                const mslam::PointCloud &,
                                const Eigen::Vector3d &,
                                const mslam::AlignmentHint &) override {
    ++script_->calls;
    if (script_->results.empty()) {
      return script_->fallback;
    }
    auto result = std::move(script_->results.front());
    script_->results.pop_front();
    return result;
  }

private:
  std::shared_ptr<AlignerScript> script_;
};

mslam::InitialAlignment rejected() {
  mslam::InitialAlignment alignment;
  alignment.reason = mslam::AlignmentReason::HighRms;
  return alignment;
}

Eigen::Affine3d smallPose() {
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  pose.linear() =
      Eigen::AngleAxisd(0.01, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  pose.translation() = Eigen::Vector3d(0.02, -0.01, 0.0);
  return pose;
}

mslam::InitialAlignment accepted(const Eigen::Affine3d &pose) {
  mslam::InitialAlignment alignment;
  alignment.reason = mslam::AlignmentReason::Accepted;
  alignment.has_pose = true;
  alignment.pose = pose;
  alignment.fit.valid = true;
  alignment.fit.matched = 9000;
  alignment.fit.points = 10000;
  alignment.fit.rms_m = 0.01;
  return alignment;
}

mslam::SlamConfiguration localizationConfig() {
  mslam::SlamConfiguration config = imuConfig();
  config.mode = mslam::SlamMode::Localization;
  config.localization.map = "room.ply";
  // Small counts keep the sequences short; the rest is the default.
  config.localization.init_scans = 3;
  config.localization.init_attempts = 2;
  config.localization.still_motion_samples = 3;
  config.localization.lost_scans = 2;
  config.localization.recover_scans = 2;
  config.localization.lost_timeout_s = 0.5;
  return config;
}

mslam::LocalizationMap roomMap(const mslam::SlamConfiguration &config) {
  mslam::LocalizationMapParameters parameters;
  parameters.voxel_size = config.map_parameters.resolution;
  parameters.max_points_per_voxel = config.map_parameters.max_points_per_voxel;
  parameters.search_radius = config.map_parameters.search_radius;
  parameters.coarse = mslam::CoarseMapParameters{0.5F, 4, 2};
  return mslam::LocalizationMap::forStartup(
      {std::make_shared<const mslam::PointCloud>(test::sampleRoom(400.0F, 1))},
      parameters);
}

// Feeds scans with their IMU samples (every 5 ms, 2 ms off the scan boundaries)
// the way the live loop does: the samples up to a little past the scan's end
// first, then the scan.
struct LocalizationFixture {
  /// @param localized_start false: a mapping start (config.mode mapping, an
  ///        empty map), for the runtime switch.
  explicit LocalizationFixture(
      mslam::SlamConfiguration config_in = localizationConfig(),
      bool localized_start = true)
      : config(std::move(config_in)) {
    script->fallback = rejected();
    if (!localized_start) {
      config.mode = mslam::SlamMode::Mapping;
      fine = makeMap(config.map_parameters);
      slam = std::make_unique<mslam::Slam>(silentLogger(), config, fine);
      pipeline = std::make_unique<mslam::SlamPipeline>(*slam, config,
                                                       silentLogger(), output);
      return;
    }
    mslam::LocalizationStart start{
        .map = roomMap(config),
        .map_path = "room.ply",
        .map_hash = "0123456789abcdef",
        .hints = {},
        .aligner = std::make_unique<ScriptedAligner>(script)};
    chunk_count = start.map.chunks().size();
    fine = start.map.registrationMap();
    version = fine->contentVersion();
    slam = std::make_unique<mslam::Slam>(silentLogger(), config, fine);
    pipeline = std::make_unique<mslam::SlamPipeline>(
        *slam, config, silentLogger(), output, std::move(start));
  }

  /// Scan @p index; @p shift_x moves it off the map (nothing to match);
  /// @p gyro is the rate of the IMU samples pushed with it.
  void feed(int index, float shift_x = 0.0F, float gyro = 0.0F) {
    auto scan = timedRoomScan(index);
    if (sampling) {
      // A different sampling of the same room each time, like real scans.
      scan.points = test::sampleRoom(
          400.0F, 1 + static_cast<unsigned>(index + seed_base));
    }
    for (auto &point : scan.points) {
      point.x += shift_x;
    }
    const std::uint64_t t_end = scan.header.timestamp + kScanPeriodNs;
    while (next_imu <= t_end + 3 * kImuPeriodNs) {
      auto sample = stationaryImu(next_imu);
      sample.gx = gyro;
      pipeline->pushImu(sample);
      next_imu += kImuPeriodNs;
    }
    ASSERT_TRUE(pipeline->imuCovers(scan)) << index;
    pipeline->processSyncedScan(scan);
  }

  mslam::LocalizationState state() const {
    return pipeline->localizer()->state();
  }

  mslam::SlamConfiguration config;
  std::shared_ptr<AlignerScript> script = std::make_shared<AlignerScript>();
  RecordingOutput output;
  std::shared_ptr<mslam::IMap> fine;
  std::optional<std::uint64_t> version;
  std::size_t chunk_count = 0;
  std::unique_ptr<mslam::Slam> slam;
  std::unique_ptr<mslam::SlamPipeline> pipeline;
  std::uint64_t next_imu = kScanBaseNs - 50'000'000ULL + 2'000'000ULL;
  bool sampling = false; ///< every scan samples the room anew (seed 1 + index)
  int seed_base = 0;     ///< ... shifted, so a later segment samples new points
};

TEST(SlamPipelineLocalization, ThePublishedMapIsTheLoadedOneOnceAndInOrder) {
  LocalizationFixture f;
  ASSERT_GT(f.chunk_count, 0U);
  ASSERT_EQ(f.output.modes_.size(), 1U);
  EXPECT_EQ(f.output.modes_.front(), mslam::SlamMode::Localization);
  EXPECT_EQ(f.output.increments_, static_cast<int>(f.chunk_count));
  EXPECT_EQ(f.output.shared_increments_, static_cast<int>(f.chunk_count));
  EXPECT_EQ(f.output.scans_, 0);
  EXPECT_EQ(f.pipeline->localizationMapPath(), "room.ply");
  EXPECT_EQ(f.pipeline->localizationMapHash(), "0123456789abcdef");
  EXPECT_NE(f.pipeline->localizer(), nullptr);
  EXPECT_FALSE(f.pipeline->lastScanTracked());

  // Initialization, an acceptance, tracking: nothing more is published.
  f.script->results.push_back(accepted(smallPose()));
  for (int i = 0; i < 9; ++i) {
    f.feed(i);
  }
  EXPECT_EQ(f.state(), mslam::LocalizationState::Tracking);
  EXPECT_EQ(f.output.increments_, static_cast<int>(f.chunk_count));
  EXPECT_EQ(f.output.clear_maps_, 0);
  EXPECT_EQ(f.output.resets_, 0);
  EXPECT_EQ(f.output.graph_status_updates_, 0);
  EXPECT_TRUE(f.output.keyframe_ids_.empty());
  // The map is the frozen one: unchanged, and a write would throw.
  EXPECT_EQ(f.fine->contentVersion(), f.version);
  mslam::PointCloud one{mslam::Point(0.0F, 0.0F, 0.0F, 1.0F)};
  EXPECT_THROW(f.fine->addScan(one), std::logic_error);
}

TEST(SlamPipelineLocalization, OneTransformedScanPerScanInEveryState) {
  LocalizationFixture f;
  // Window 1 is rejected, window 2 accepted (scans 3 to 5); scan 6 confirms.
  f.script->results.push_back(rejected());
  f.script->results.push_back(accepted(smallPose()));
  int fed = 0;
  const auto feed = [&](float shift = 0.0F, float gyro = 0.0F) {
    f.feed(fed, shift, gyro);
    ++fed;
    EXPECT_EQ(f.output.scans_, fed);
  };

  // Initializing: the prior, once per scan, no IMU poses.
  for (int i = 0; i < 3; ++i) {
    const int before = f.output.pose_updates_;
    feed();
    EXPECT_EQ(f.state(), mslam::LocalizationState::Initializing);
    EXPECT_EQ(f.output.pose_updates_, before + 1) << i;
    EXPECT_FALSE(f.pipeline->lastScanTracked());
  }
  for (int i = 0; i < 3; ++i) {
    feed();
  }
  EXPECT_EQ(f.pipeline->localizer()->counters().accepted, 1U);
  EXPECT_EQ(f.state(), mslam::LocalizationState::Tracking);
  EXPECT_FALSE(f.pipeline->lastScanTracked()); // the accepting scan
  feed();                                      // confirms and tracks
  EXPECT_TRUE(f.pipeline->lastScanTracked());
  feed();
  EXPECT_TRUE(f.pipeline->lastScanTracked());
  EXPECT_EQ(f.state(), mslam::LocalizationState::Tracking);
  EXPECT_GT(f.output.pose_updates_, 10); // per IMU sample while tracking

  // Off the map: Lost after lost_scans bad scans, still tracked rows.
  feed(5.0F);
  feed(5.0F);
  EXPECT_EQ(f.state(), mslam::LocalizationState::Lost);
  EXPECT_TRUE(f.pipeline->lastScanTracked());
  // Lost for more than lost_timeout_s (0.5 s = 5 scans): waiting for a pose.
  while (f.state() == mslam::LocalizationState::Lost && fed < 40) {
    feed(5.0F);
  }
  ASSERT_EQ(f.state(), mslam::LocalizationState::WaitingForPose);
  EXPECT_FALSE(f.pipeline->lastScanTracked());

  // Waiting: nothing is predicted or registered, the pose is frozen and
  // published once per scan, the scan is still drawn.
  const auto frozen = f.output.last_pose_;
  const int rows = static_cast<int>(f.pipeline->scanRecords().size());
  for (int i = 0; i < 3; ++i) {
    const int before = f.output.pose_updates_;
    feed();
    EXPECT_EQ(f.output.pose_updates_, before + 1);
    EXPECT_EQ(f.output.last_pose_, frozen);
  }
  EXPECT_EQ(static_cast<int>(f.pipeline->scanRecords().size()), rows);
  EXPECT_EQ(f.script->calls, 2U); // the aligner was not asked again
  EXPECT_EQ(f.output.increments_, static_cast<int>(f.chunk_count));
  EXPECT_EQ(f.fine->contentVersion(), f.version);
}

// Localization: a trust per scan that ends in Tracking; none while
// Initializing, for the accepting scan, or for Lost scans.
TEST(SlamPipelineLocalization, PublishesTheTrustOfTrackingScansOnly) {
  LocalizationFixture f;
  f.script->results.push_back(rejected());
  f.script->results.push_back(accepted(smallPose()));
  const auto values = [&f] {
    return std::count_if(f.output.trust_.begin(), f.output.trust_.end(),
                         [](const auto &trust) { return trust.has_value(); });
  };
  int fed = 0;
  for (; fed < 6; ++fed) { // two windows of three: rejected, accepted
    f.feed(fed);
  }
  ASSERT_EQ(f.state(), mslam::LocalizationState::Tracking);
  EXPECT_EQ(values(), 0);
  f.feed(fed++); // confirms and tracks
  f.feed(fed++);
  EXPECT_EQ(values(), 2);
  EXPECT_TRUE(f.output.trust_.back().has_value());

  // Off the map: the first bad scan is still Tracking (it has one), the
  // second is Lost (none).
  f.feed(fed++, 5.0F);
  ASSERT_EQ(f.state(), mslam::LocalizationState::Tracking);
  EXPECT_EQ(values(), 3);
  EXPECT_TRUE(f.output.trust_.back().has_value());
  f.feed(fed++, 5.0F);
  ASSERT_EQ(f.state(), mslam::LocalizationState::Lost);
  EXPECT_FALSE(f.output.trust_.back().has_value());
  f.feed(fed++, 5.0F);
  EXPECT_EQ(values(), 3);
  EXPECT_FALSE(f.output.trust_.back().has_value());

  f.pipeline->reset();
  EXPECT_FALSE(f.output.trust_.back().has_value());
}

// A SetPose ends Tracking between two scans: the trust goes at once.
TEST(SlamPipelineLocalization, ASetPoseTakesTheTrustAway) {
  LocalizationFixture f;
  f.script->results.push_back(accepted(smallPose()));
  for (int i = 0; i < 5; ++i) {
    f.feed(i);
  }
  ASSERT_EQ(f.state(), mslam::LocalizationState::Tracking);
  ASSERT_TRUE(f.output.trust_.back().has_value());

  f.pipeline->setPose(mslam::AlignmentHint{}, true, 1);
  ASSERT_EQ(f.state(), mslam::LocalizationState::Initializing);
  EXPECT_FALSE(f.output.trust_.back().has_value());
}

TEST(SlamPipelineLocalization, TheEstimatorIsUntouchedWhileInitializing) {
  LocalizationFixture f;
  const mslam::SlamState before = f.slam->state();
  const Eigen::Affine3d pose_before = f.slam->getTransform();
  for (int i = 0; i < 2; ++i) {
    f.feed(i);
  }
  EXPECT_EQ(f.slam->state().position, before.position);
  EXPECT_EQ(f.slam->state().rotation, before.rotation);
  EXPECT_EQ(f.slam->state().velocity, before.velocity);
  EXPECT_EQ(f.slam->state().gyro_bias, before.gyro_bias);
  EXPECT_EQ(f.slam->state().accel_bias, before.accel_bias);
  EXPECT_TRUE(f.slam->getTransform().isApprox(pose_before, 0.0));
  const auto &stats = f.slam->registrationStats();
  EXPECT_EQ(stats.imu_scans + stats.lidar_only_scans +
                stats.dead_reckoning_scans,
            0U);
  EXPECT_EQ(stats.preintegrated_seconds, 0.0);
  EXPECT_FALSE(f.slam->lastFirstRound().valid);
}

TEST(SlamPipelineLocalization,
     AnAcceptanceResetsTheEstimatorAtItsPoseAndStamp) {
  LocalizationFixture f;
  f.script->results.push_back(accepted(smallPose()));
  f.feed(0);
  f.feed(1);
  f.feed(2); // the window is complete: accepted
  ASSERT_EQ(f.state(), mslam::LocalizationState::Tracking);
  EXPECT_EQ(f.pipeline->localizationAcceptedScan(), 3U);
  EXPECT_FALSE(f.pipeline->localizationConfirmedScan());
  const Eigen::Affine3d at_accept = f.slam->getTransform();
  EXPECT_TRUE(at_accept.isApprox(smallPose(), 1e-12));
  EXPECT_EQ(f.slam->state().velocity, Eigen::Vector3d::Zero());
  EXPECT_EQ(f.slam->registrationStats().preintegrated_seconds, 0.0);

  f.feed(3); // confirmed, then registered from the reset stamp
  EXPECT_EQ(f.pipeline->localizationConfirmedScan(), 4U);
  // The reset put the IMU clock at the accepting scan's end, so the first
  // registered scan integrated exactly one scan period of IMU time.
  EXPECT_NEAR(f.slam->registrationStats().preintegrated_seconds, 0.1, 1e-6);
  EXPECT_EQ(f.slam->registrationStats().imu_scans, 1U);
  // Registered against the map the scan is made of: back to the identity.
  EXPECT_LT((f.slam->getTransform().translation()).norm(), 0.02);
}

TEST(SlamPipelineLocalization, TheWindowGetsRowsWhenTheAcceptanceIsConfirmed) {
  LocalizationFixture f;
  f.script->results.push_back(accepted(smallPose()));
  for (int i = 0; i < 3; ++i) {
    f.feed(i);
  }
  EXPECT_TRUE(f.pipeline->scanRecords().empty()); // provisional until now
  f.feed(3);
  const auto &records = f.pipeline->scanRecords();
  ASSERT_EQ(records.size(), 4U); // the window's 3 scans and the tracked one
  const auto stamp_of = [](int index) {
    return static_cast<std::int64_t>(
        kScanBaseNs + static_cast<std::uint64_t>(index) * kScanPeriodNs +
        kScanPeriodNs);
  };
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(records[i].stamp_ns, stamp_of(i));
    EXPECT_TRUE(records[i].T_odom_scan.isApprox(smallPose(), 1e-12));
    EXPECT_EQ(records[i].keyframe_id, -1);
    EXPECT_FALSE(records[i].seed);
  }
  EXPECT_EQ(records[3].stamp_ns, stamp_of(3));
  EXPECT_EQ(records[3].keyframe_id, -1);
  EXPECT_FALSE(records[3].seed);
  EXPECT_TRUE(records[3].T_odom_scan.isApprox(f.slam->getTransform(), 1e-12));
  f.feed(4);
  EXPECT_EQ(f.pipeline->scanRecords().size(), 5U);
}

TEST(SlamPipelineLocalization, ADiscardedAcceptanceWritesNothing) {
  LocalizationFixture f;
  f.script->results.push_back(accepted(smallPose()));
  for (int i = 0; i < 3; ++i) {
    f.feed(i);
  }
  ASSERT_EQ(f.state(), mslam::LocalizationState::Tracking);
  // The sensor moves while the alignment ran: the next scan's samples say so.
  f.feed(3, 0.0F, /*gyro=*/2.0F);
  EXPECT_EQ(f.state(), mslam::LocalizationState::Initializing);
  EXPECT_EQ(f.pipeline->localizer()->counters().discarded_acceptances, 1U);
  EXPECT_TRUE(f.pipeline->scanRecords().empty());
  EXPECT_FALSE(f.pipeline->lastScanTracked());
  EXPECT_FALSE(f.pipeline->localizationConfirmedScan());
  EXPECT_EQ(f.output.scans_, 4);
}

TEST(SlamPipelineLocalization, NoRowsWhileWaitingForAPose) {
  auto config = localizationConfig();
  config.localization.init_attempts = 1;
  LocalizationFixture f(config);
  for (int i = 0; i < 6; ++i) {
    f.feed(i);
  }
  EXPECT_EQ(f.state(), mslam::LocalizationState::WaitingForPose);
  EXPECT_TRUE(f.pipeline->scanRecords().empty());
  EXPECT_EQ(f.output.scans_, 6);
  EXPECT_EQ(f.script->calls, 1U);
  EXPECT_FALSE(f.pipeline->localizationAcceptedScan());
}

TEST(SlamPipelineLocalization,
     ThePipelineRefusesWhatItCannotRunBeforePublishing) {
  const auto expect_refused = [](auto make) {
    RecordingOutput output;
    EXPECT_THROW(make(output), std::invalid_argument);
    EXPECT_TRUE(output.modes_.empty());
    EXPECT_EQ(output.increments_, 0);
    EXPECT_EQ(output.pose_updates_, 0);
  };
  const auto config = localizationConfig();

  // Localization without a map.
  expect_refused([&](RecordingOutput &output) {
    const auto map = makeMap(config.map_parameters);
    mslam::Slam slam(silentLogger(), config, map);
    mslam::SlamPipeline pipeline(slam, config, silentLogger(), output);
  });
  // A Slam on some other map than the LocalizationMap's fine map.
  expect_refused([&](RecordingOutput &output) {
    mslam::LocalizationStart start{.map = roomMap(config)};
    const auto other = makeMap(config.map_parameters);
    mslam::Slam slam(silentLogger(), config, other);
    mslam::SlamPipeline pipeline(slam, config, silentLogger(), output,
                                 std::move(start));
  });
  // A map with the mapping mode.
  expect_refused([&](RecordingOutput &output) {
    auto mapping = config;
    mapping.mode = mslam::SlamMode::Mapping;
    mslam::LocalizationStart start{.map = roomMap(mapping)};
    const auto fine = start.map.registrationMap();
    mslam::Slam slam(silentLogger(), mapping, fine);
    mslam::SlamPipeline pipeline(slam, mapping, silentLogger(), output,
                                 std::move(start));
  });
  // No IMU: stillness and the alignment need it.
  expect_refused([&](RecordingOutput &output) {
    auto no_imu = config;
    no_imu.with_imu = false;
    mslam::LocalizationStart start{.map = roomMap(no_imu)};
    const auto fine = start.map.registrationMap();
    mslam::Slam slam(silentLogger(), no_imu, fine);
    mslam::SlamPipeline pipeline(slam, no_imu, silentLogger(), output,
                                 std::move(start));
  });
}

TEST(SlamPipelineLocalization, TheLowLevelEntryPointsAreRefused) {
  LocalizationFixture f;
  EXPECT_THROW(f.pipeline->processImu(stationaryImu(kScanBaseNs)),
               std::logic_error);
  EXPECT_THROW(f.pipeline->processScan(timedRoomScan(0), {}), std::logic_error);
  EXPECT_EQ(f.output.scans_, 0);
}

TEST(SlamPipelineLocalization, TheDefaultAlignerIsBuiltFromTheConfig) {
  // No aligner given: the pipeline builds an InitialAligner from the init_*
  // keys; it constructs, and starts Initializing with the config's one hint.
  auto config = localizationConfig();
  config.localization.init_coarse_resolution = 0.5;
  mslam::LocalizationStart start{.map = roomMap(config)};
  const auto fine = start.map.registrationMap();
  mslam::Slam slam(silentLogger(), config, fine);
  RecordingOutput output;
  mslam::SlamPipeline pipeline(slam, config, silentLogger(), output,
                               std::move(start));
  ASSERT_NE(pipeline.localizer(), nullptr);
  EXPECT_EQ(pipeline.localizer()->hints().size(), 1U);
  EXPECT_EQ(pipeline.localizer()->state(),
            mslam::LocalizationState::Initializing);
}

TEST(SlamPipeline, InMappingTheLastScanHasARowExceptTheSeedScans) {
  Fixture f;
  EXPECT_EQ(f.pipeline.localizer(), nullptr);
  EXPECT_FALSE(f.pipeline.lastScanTracked());
  const auto scan = roomScan();
  for (int i = 0; i < mslam::SlamPipeline::kInitScans; ++i) {
    f.pipeline.processScan(scan, {});
    EXPECT_FALSE(f.pipeline.lastScanTracked()) << i;
  }
  f.pipeline.processScan(scan, {});
  EXPECT_TRUE(f.pipeline.lastScanTracked());
}

// --- the runtime mode switch -------------------------------------------------

mslam::SlamConfiguration switchConfig(mslam::SlamStrategy strategy) {
  auto config = localizationConfig();
  config.strategy = strategy;
  if (strategy == mslam::SlamStrategy::PoseGraph) {
    config.pose_graph = poseGraphConfig().pose_graph;
    // As loadConfig() derives them from `map`: the mini maps own voxels of the
    // map's resolution and up to its points per voxel.
    config.pose_graph.mini_map_voxel_size = config.map_parameters.resolution;
    config.pose_graph.max_points_per_voxel =
        config.map_parameters.max_points_per_voxel;
  }
  return config;
}

constexpr int kSeeds = mslam::SlamPipeline::kInitScans;

// A localization start tracking from scan 0: accepted at the first window of
// init_scans, confirmed by the next scan, tracked after. Feeds @p scans scans.
void startTracking(LocalizationFixture &f, int scans = 7) {
  f.script->results.push_back(accepted(smallPose()));
  for (int i = 0; i < scans; ++i) {
    f.feed(i);
  }
  ASSERT_EQ(f.state(), mslam::LocalizationState::Tracking);
  ASSERT_FALSE(f.pipeline->localizer()->wantsScan());
}

std::size_t mapPoints(const mslam::IMap &map) {
  return map.getPointCloudRepresentation().size();
}

void expectPoseNear(const mslam::Pose3D &a, const mslam::Pose3D &b,
                    double tolerance) {
  EXPECT_LT((a - b).norm(), tolerance)
      << a.transpose() << " vs " << b.transpose();
}

TEST(SlamPipelineSwitch, MappingToLocalizationWithOdometryFreezesTheMap) {
  LocalizationFixture f(switchConfig(mslam::SlamStrategy::Odometry), false);
  f.sampling = true;
  const int scans = kSeeds + 8;
  for (int i = 0; i < scans; ++i) {
    f.feed(i);
  }
  ASSERT_EQ(f.pipeline->localizer(), nullptr);
  const mslam::Pose3D before = f.output.last_pose_;
  const std::size_t published_points = f.output.increment_points_;
  const int increments = f.output.increments_;
  const int pose_updates = f.output.pose_updates_;
  const auto records = f.pipeline->scanRecords();

  const mslam::ModeChange change =
      f.pipeline->setMode(mslam::SlamMode::Localization);
  ASSERT_TRUE(change.switched()) << change.reason;
  EXPECT_EQ(change.mode, mslam::SlamMode::Localization);
  // The frozen map holds exactly what was published (odometry: the increments
  // are what the registration map added, in the map frame).
  EXPECT_EQ(change.map_points, published_points);
  EXPECT_EQ(change.map_points, mapPoints(*f.fine));
  EXPECT_GT(change.map_voxels, 0U);
  EXPECT_GE(change.build_ms, 0.0);

  ASSERT_NE(f.pipeline->localizer(), nullptr);
  EXPECT_EQ(f.state(), mslam::LocalizationState::Tracking);
  EXPECT_FALSE(f.pipeline->localizer()->wantsScan());
  EXPECT_TRUE(f.pipeline->localizer()->map().hasCoarseMap());
  EXPECT_EQ(f.pipeline->mode(), mslam::SlamMode::Localization);
  ASSERT_EQ(f.output.modes_.size(), 2U);
  EXPECT_EQ(f.output.modes_[1], mslam::SlamMode::Localization);
  // Nothing re-published, the epoch stays, and one pose: the same one.
  EXPECT_EQ(f.output.increments_, increments);
  EXPECT_EQ(f.output.resets_, 0);
  EXPECT_EQ(f.output.clear_maps_, 0);
  EXPECT_EQ(f.output.pose_updates_, pose_updates + 1);
  expectPoseNear(f.output.last_pose_, before, 1e-12);
  // The estimator registers in the frozen map now.
  EXPECT_NE(f.slam->map().get(), f.fine.get());
  EXPECT_EQ(f.slam->map().get(), &f.pipeline->localizer()->map().map());

  const auto version = f.pipeline->localizer()->map().map().contentVersion();
  ASSERT_TRUE(version.has_value());
  for (int i = scans; i < scans + 6; ++i) {
    f.feed(i);
    EXPECT_EQ(f.state(), mslam::LocalizationState::Tracking) << i;
    EXPECT_TRUE(f.pipeline->lastScanTracked()) << i;
    EXPECT_EQ(f.output.scans_, i + 1);
  }
  EXPECT_EQ(f.output.increments_, increments); // no map increment localizing
  EXPECT_EQ(f.pipeline->localizer()->map().map().contentVersion(), version);
  EXPECT_EQ(f.pipeline->localizer()->counters().tracked_scans, 6U);
  EXPECT_EQ(f.pipeline->localizer()->counters().lost_scans, 0U);

  // The rows so far are unchanged and the new ones follow them, map frame.
  const auto &after = f.pipeline->scanRecords();
  ASSERT_EQ(after.size(), records.size() + 6);
  for (std::size_t i = 0; i < records.size(); ++i) {
    EXPECT_EQ(after[i].stamp_ns, records[i].stamp_ns);
    EXPECT_TRUE(after[i].T_odom_scan.matrix() ==
                records[i].T_odom_scan.matrix());
    EXPECT_EQ(after[i].seed, records[i].seed);
  }
  for (std::size_t i = records.size(); i < after.size(); ++i) {
    EXPECT_EQ(after[i].keyframe_id, -1);
    EXPECT_FALSE(after[i].seed);
  }
  // The first row of the new segment is where the old one left off.
  EXPECT_LT((after[records.size()].T_odom_scan.translation() -
             records.back().T_odom_scan.translation())
                .norm(),
            0.05);

  ASSERT_EQ(f.pipeline->modeSegments().size(), 2U);
  EXPECT_EQ(f.pipeline->modeSegments()[0].mode, mslam::SlamMode::Mapping);
  EXPECT_EQ(f.pipeline->modeSegments()[1].mode, mslam::SlamMode::Localization);
  EXPECT_EQ(*f.pipeline->modeSegments()[1].start_ns,
            after[records.size()].stamp_ns);
  EXPECT_EQ(*f.pipeline->modeSegments()[0].start_ns, records.front().stamp_ns);
}

TEST(SlamPipelineSwitch,
     MappingToLocalizationWithThePoseGraphMovesIntoTheMapFrame) {
  LocalizationFixture f(switchConfig(mslam::SlamStrategy::PoseGraph), false);
  f.sampling = true;
  const int scans = kSeeds + 30;
  for (int i = 0; i < scans; ++i) {
    f.feed(i);
  }
  ASSERT_NE(f.pipeline->backendResult(), nullptr);
  // The loop edges moved the map frame a little: the test proves nothing
  // otherwise.
  ASSERT_FALSE(f.pipeline->mapFromOdom().matrix().isIdentity(0.0));

  // The final result is what the switch freezes and fixes the rows with: take
  // it first, so the pose before can be compared exactly.
  f.pipeline->finish();
  const auto result = f.pipeline->backendResult();
  ASSERT_NE(result, nullptr);
  const Eigen::Affine3d map_pose =
      f.pipeline->mapFromOdom() * f.slam->getTransform();
  const auto records = f.pipeline->scanRecords();
  const auto rows = mslam::resolveTrajectory(records, result.get());
  const int increments = f.output.increments_;
  const int clears = f.output.clear_maps_;
  std::size_t cloud_points = 0;
  for (const auto &cloud : result->map_clouds) {
    cloud_points += cloud->size();
  }

  const mslam::ModeChange change =
      f.pipeline->setMode(mslam::SlamMode::Localization);
  ASSERT_TRUE(change.switched()) << change.reason;
  EXPECT_EQ(f.pipeline->backendResult(), nullptr); // the back end is released
  EXPECT_TRUE(f.pipeline->mapFromOdom().matrix().isIdentity(0.0));
  // The map was not re-sent by the switch (the drain changed nothing).
  EXPECT_EQ(f.output.increments_, increments);
  EXPECT_EQ(f.output.clear_maps_, clears);
  EXPECT_EQ(f.output.resets_, 0);
  // The frozen map is built from the keyframe clouds of the final result. It
  // keeps up to N points per voxel of the map frame: where a loop correction
  // moved keyframes against each other their voxels overlap and the excess is
  // dropped (equal to the published points only without corrections; in this
  // static room every keyframe overlaps all the others).
  EXPECT_LE(change.map_points, cloud_points);
  EXPECT_GT(change.map_points, cloud_points / 2);
  EXPECT_EQ(change.map_points,
            f.pipeline->localizer()->map().statistics().points_kept);

  // No pose jump: the pose shown is the map pose of before, to rounding.
  const Eigen::Affine3d now = f.slam->getTransform();
  EXPECT_LT((now.translation() - map_pose.translation()).norm(), 1e-9);
  EXPECT_LT((now.linear() - map_pose.linear()).norm(), 1e-9);
  {
    const Eigen::Matrix3d rotation = map_pose.linear();
    const Eigen::Vector3d euler = mslam::rotationToEuler(rotation);
    const Eigen::Vector3d translation = map_pose.translation();
    mslam::Pose3D expected;
    expected << translation.x(), translation.y(), translation.z(), euler.x(),
        euler.y(), euler.z();
    expectPoseNear(f.output.last_pose_, expected, 1e-9);
  }

  // The rows are fixed: map-frame, keyframe -1, as resolved with the result.
  const auto &fixed = f.pipeline->scanRecords();
  ASSERT_EQ(fixed.size(), records.size());
  for (std::size_t i = 0; i < fixed.size(); ++i) {
    EXPECT_EQ(fixed[i].keyframe_id, -1);
    EXPECT_EQ(fixed[i].stamp_ns, records[i].stamp_ns);
    EXPECT_EQ(fixed[i].seed, records[i].seed);
    EXPECT_TRUE(fixed[i].T_odom_scan.matrix() == rows[i].pose.matrix()) << i;
  }
  // ... and later scans change nothing about them (the back end is gone).
  const auto fixed_copy = fixed;
  for (int i = scans; i < scans + 8; ++i) {
    f.feed(i);
    EXPECT_EQ(f.state(), mslam::LocalizationState::Tracking) << i;
  }
  ASSERT_EQ(f.pipeline->scanRecords().size(), fixed_copy.size() + 8);
  for (std::size_t i = 0; i < fixed_copy.size(); ++i) {
    EXPECT_TRUE(f.pipeline->scanRecords()[i].T_odom_scan.matrix() ==
                fixed_copy[i].T_odom_scan.matrix());
  }
  // The registration in the map frame still fits the frozen map: the pose
  // stays where it was (a static room).
  EXPECT_LT(
      (f.slam->getTransform().translation() - map_pose.translation()).norm(),
      0.05);
}

TEST(SlamPipelineSwitch, ARefusalChangesNothing) {
  // While seeding.
  {
    LocalizationFixture f(switchConfig(mslam::SlamStrategy::Odometry), false);
    f.sampling = true;
    for (int i = 0; i < kSeeds - 3; ++i) {
      f.feed(i);
    }
    const auto change = f.pipeline->setMode(mslam::SlamMode::Localization);
    EXPECT_TRUE(change.refused());
    EXPECT_NE(change.reason.find("seeding"), std::string::npos)
        << change.reason;
    EXPECT_EQ(change.mode, mslam::SlamMode::Mapping);
    EXPECT_EQ(f.pipeline->localizer(), nullptr);
    EXPECT_EQ(f.output.modes_.size(), 1U);
    EXPECT_EQ(f.slam->map().get(), f.fine.get());
  }
  // An empty published map: seeds that saw nothing.
  {
    LocalizationFixture f(switchConfig(mslam::SlamStrategy::Odometry), false);
    mslam::Scan empty = timedRoomScan(0);
    empty.points.clear();
    for (int i = 0; i < kSeeds; ++i) {
      f.pipeline->processScan(empty, {});
    }
    ASSERT_FALSE(f.pipeline->seeding());
    const auto change = f.pipeline->setMode(mslam::SlamMode::Localization);
    EXPECT_TRUE(change.refused());
    EXPECT_NE(change.reason.find("empty"), std::string::npos) << change.reason;
    EXPECT_EQ(f.pipeline->localizer(), nullptr);
  }
  // No IMU: both directions.
  {
    Fixture f;
    ASSERT_FALSE(f.config.with_imu);
    feed(f, kSeeds + 3);
    const auto change = f.pipeline.setMode(mslam::SlamMode::Localization);
    EXPECT_TRUE(change.refused());
    EXPECT_EQ(f.pipeline.localizer(), nullptr);
    EXPECT_EQ(f.output.modes_.size(), 1U);
  }
  // To mapping without a pose: Initializing, an acceptance not yet confirmed.
  {
    LocalizationFixture f;
    f.script->results.push_back(accepted(smallPose()));
    f.feed(0);
    auto change = f.pipeline->setMode(mslam::SlamMode::Mapping);
    EXPECT_TRUE(change.refused());
    EXPECT_NE(change.reason.find("initializing"), std::string::npos)
        << change.reason;
    f.feed(1);
    f.feed(2); // accepted, not yet confirmed
    ASSERT_EQ(f.state(), mslam::LocalizationState::Tracking);
    ASSERT_TRUE(f.pipeline->localizer()->wantsScan());
    change = f.pipeline->setMode(mslam::SlamMode::Mapping);
    EXPECT_TRUE(change.refused());
    EXPECT_NE(change.reason.find("confirmed"), std::string::npos)
        << change.reason;
    EXPECT_NE(f.pipeline->localizer(), nullptr);
    EXPECT_EQ(f.output.modes_.size(), 1U);
    f.feed(3); // confirmed
    EXPECT_TRUE(f.pipeline->setMode(mslam::SlamMode::Mapping).switched());
  }
  // Lost, and waiting.
  {
    LocalizationFixture f;
    startTracking(f);
    int index = 7;
    while (f.state() == mslam::LocalizationState::Tracking) {
      f.feed(index++, 5.0F);
    }
    ASSERT_EQ(f.state(), mslam::LocalizationState::Lost);
    auto change = f.pipeline->setMode(mslam::SlamMode::Mapping);
    EXPECT_TRUE(change.refused());
    EXPECT_NE(change.reason.find("lost"), std::string::npos) << change.reason;
    while (f.state() == mslam::LocalizationState::Lost && index < 60) {
      f.feed(index++, 5.0F);
    }
    ASSERT_EQ(f.state(), mslam::LocalizationState::WaitingForPose);
    change = f.pipeline->setMode(mslam::SlamMode::Mapping);
    EXPECT_TRUE(change.refused());
    EXPECT_EQ(f.output.modes_.size(), 1U);
  }
}

TEST(SlamPipelineSwitch, TheCurrentModeIsANoOp) {
  LocalizationFixture f(switchConfig(mslam::SlamStrategy::Odometry), false);
  f.sampling = true;
  for (int i = 0; i < kSeeds + 3; ++i) {
    f.feed(i);
  }
  const int poses = f.output.pose_updates_;
  auto change = f.pipeline->setMode(mslam::SlamMode::Mapping);
  EXPECT_EQ(change.result, mslam::ModeChange::Result::NoOp);
  EXPECT_EQ(change.mode, mslam::SlamMode::Mapping);
  EXPECT_EQ(f.output.modes_.size(), 1U);
  EXPECT_EQ(f.output.pose_updates_, poses);
  ASSERT_TRUE(f.pipeline->setMode(mslam::SlamMode::Localization).switched());
  change = f.pipeline->setMode(mslam::SlamMode::Localization);
  EXPECT_EQ(change.result, mslam::ModeChange::Result::NoOp);
  EXPECT_EQ(f.output.modes_.size(), 2U);
}

TEST(SlamPipelineSwitch, LocalizationToMappingExtendsTheFrozenMap) {
  LocalizationFixture f(switchConfig(mslam::SlamStrategy::Odometry));
  startTracking(f);
  const std::size_t frozen_points = mapPoints(*f.fine);
  const std::size_t published = f.output.increment_points_;
  const auto background = f.pipeline->backgroundClouds();
  ASSERT_FALSE(background.empty());
  const mslam::Pose3D before = f.output.last_pose_;
  const int increments = f.output.increments_;

  const auto change = f.pipeline->setMode(mslam::SlamMode::Mapping);
  ASSERT_TRUE(change.switched()) << change.reason;
  EXPECT_EQ(f.pipeline->localizer(), nullptr);
  EXPECT_EQ(f.pipeline->mode(), mslam::SlamMode::Mapping);
  EXPECT_FALSE(f.pipeline->seeding()); // no seeding after a switch
  ASSERT_EQ(f.output.modes_.size(), 2U);
  EXPECT_EQ(f.output.modes_[1], mslam::SlamMode::Mapping);
  expectPoseNear(f.output.last_pose_, before, 1e-12);
  EXPECT_EQ(f.output.increments_, increments);
  // The same VoxelHashMap, unfrozen, holding what it held; same content
  // version (the unfreeze changes nothing a search could see).
  EXPECT_EQ(f.slam->map().get(), f.fine.get());
  EXPECT_EQ(mapPoints(*f.fine), frozen_points);
  EXPECT_EQ(f.fine->contentVersion(), f.version);
  EXPECT_TRUE(f.pipeline->mapFromOdom().matrix().isIdentity(0.0));

  // New scans add points to it and publish them, as increments.
  f.sampling = true;
  f.seed_base = 100;
  for (int i = 7; i < 14; ++i) {
    f.feed(i);
    EXPECT_TRUE(f.pipeline->lastScanTracked());
  }
  EXPECT_GT(mapPoints(*f.fine), frozen_points);
  EXPECT_NE(f.fine->contentVersion(), f.version);
  EXPECT_EQ(f.output.increments_, increments + 7);
  EXPECT_GT(f.output.increment_points_, published);
  EXPECT_EQ(f.output.increment_points_ - published,
            mapPoints(*f.fine) - frozen_points);
  // Everything frozen is still there.
  std::size_t checked = 0;
  for (const auto &cloud : background) {
    for (std::size_t i = 0; i < cloud->size(); i += 37) {
      EXPECT_LT(f.fine->getClosestNeighbor((*cloud)[i]).squared_distance,
                1e-6F);
      ++checked;
    }
  }
  EXPECT_GT(checked, 100U);
  // The rows continue in the same frame, no seeds.
  for (const auto &record : f.pipeline->scanRecords()) {
    EXPECT_FALSE(record.seed);
    EXPECT_EQ(record.keyframe_id, -1);
  }
  ASSERT_EQ(f.pipeline->modeSegments().size(), 2U);
}

TEST(SlamPipelineSwitch, PruningResumesAfterTheSwitchToMapping) {
  auto config = switchConfig(mslam::SlamStrategy::Odometry);
  config.map_parameters.max_range = 1.0F;
  LocalizationFixture f(config);
  startTracking(f);
  const std::size_t frozen_points = mapPoints(*f.fine);
  ASSERT_GT(frozen_points, 1000U);
  // Localizing never prunes the frozen map (it throws on a write).
  f.feed(7);
  EXPECT_EQ(mapPoints(*f.fine), frozen_points);
  ASSERT_TRUE(f.pipeline->setMode(mslam::SlamMode::Mapping).switched());
  f.feed(8);
  EXPECT_LT(mapPoints(*f.fine), frozen_points / 2);
  EXPECT_GT(mapPoints(*f.fine), 0U);
}

TEST(SlamPipelineSwitch,
     LocalizationToMappingWithThePoseGraphStartsAKeyframeEpoch) {
  LocalizationFixture f(switchConfig(mslam::SlamStrategy::PoseGraph));
  startTracking(f);
  // The loaded map was the background all along: its chunks, consolidated.
  const auto background = f.pipeline->backgroundClouds();
  const std::size_t m = background.size();
  ASSERT_GT(m, 0U);
  std::size_t background_points = 0;
  for (const auto &cloud : background) {
    EXPECT_LE(cloud->size(), mslam::LocalizationMap::kMaxChunkPoints);
    background_points += cloud->size();
  }
  EXPECT_EQ(background_points, f.output.increment_points_);
  EXPECT_EQ(f.output.keyframe_resets_, 0);
  EXPECT_EQ(f.pipeline->backendResult(), nullptr);
  const mslam::Pose3D before = f.output.last_pose_;
  const Eigen::Affine3d pose_before = f.slam->getTransform();

  ASSERT_TRUE(f.pipeline->setMode(mslam::SlamMode::Mapping).switched());
  expectPoseNear(f.output.last_pose_, before, 1e-12);
  EXPECT_EQ(f.output.keyframe_resets_, 1);
  EXPECT_EQ(f.output.resets_, 0); // the map epoch is not touched
  EXPECT_EQ(f.output.clear_maps_, 0);
  EXPECT_EQ(f.pipeline->backgroundKeyframes(), m);
  // The background as fixed keyframes 0..m-1 at the identity, then the table.
  ASSERT_EQ(f.output.keyframe_ids_.size(), m);
  for (std::size_t i = 0; i < m; ++i) {
    EXPECT_EQ(f.output.keyframe_ids_[i], i);
    EXPECT_TRUE(f.output.keyframe_poses_[i].matrix().isIdentity(0.0));
    EXPECT_EQ(f.output.keyframe_clouds_[i], background[i]);
  }
  ASSERT_EQ(f.output.last_pose_table_.size(), m);
  // The reset comes before the background keyframes.
  const auto &events = f.output.events_;
  const auto reset_at = std::find(events.begin(), events.end(),
                                  RecordingOutput::Event::ResetKeyframes);
  ASSERT_NE(reset_at, events.end());
  EXPECT_EQ(*(reset_at + 1), RecordingOutput::Event::AddKeyframe);

  // The new back end's first keyframe opens at the current pose (its gauge is
  // not the identity), and its keyframes come with ids offset by m.
  f.sampling = true;
  f.seed_base = 100;
  for (int i = 7; i < 7 + 30; ++i) {
    f.feed(i);
  }
  const auto result = f.pipeline->backendResult();
  ASSERT_NE(result, nullptr);
  ASSERT_GE(result->poses.size(), 3U);
  EXPECT_LT(
      (result->poses_odom[0].translation() - pose_before.translation()).norm(),
      0.05);
  EXPECT_FALSE(result->poses_odom[0].matrix().isIdentity(1e-6));
  ASSERT_EQ(f.output.keyframe_ids_.size(), m + result->poses.size());
  for (std::size_t i = 0; i < f.output.keyframe_ids_.size(); ++i) {
    EXPECT_EQ(f.output.keyframe_ids_[i], i);
  }
  for (std::size_t k = 0; k < result->poses.size(); ++k) {
    EXPECT_EQ(f.output.keyframe_clouds_[m + k], result->mini_maps[k]);
    // The pose the keyframe was sent with; a later optimization may have
    // moved it a little since.
    EXPECT_LT((f.output.keyframe_poses_[m + k].translation() -
               result->poses[k].translation())
                  .norm(),
              0.05);
  }
  // GraphStatus counts the back end's keyframes, not the background's.
  EXPECT_EQ(f.output.last_graph_status_.keyframes, result->poses.size());
  // No loop closes against the background: every loop edge is between the new
  // keyframes (ids of the back end).
  for (const auto &edge : result->edges) {
    EXPECT_LT(edge.from, result->poses.size());
    EXPECT_LT(edge.to, result->poses.size());
  }
  // A pose table, when an optimization sent one, is m identities then the
  // back end's poses.
  if (!f.output.last_pose_table_.empty()) {
    ASSERT_GE(f.output.last_pose_table_.size(), m);
    for (std::size_t i = 0; i < m; ++i) {
      EXPECT_TRUE(f.output.last_pose_table_[i].matrix().isIdentity(0.0));
    }
    EXPECT_LE(f.output.last_pose_table_.size(), m + result->poses.size());
  }

  // A re-send publishes the background first, then the keyframe clouds.
  f.pipeline->finish();
  const auto last_clear = std::find(events.rbegin(), events.rend(),
                                    RecordingOutput::Event::ClearMap);
  ASSERT_NE(last_clear, events.rend());
  auto it = last_clear.base();
  const auto final_result = f.pipeline->backendResult();
  for (std::size_t i = 0; i < m; ++i, ++it) {
    ASSERT_NE(it, events.end());
    EXPECT_EQ(*it, RecordingOutput::Event::SharedIncrement);
  }
  std::size_t shared = 0;
  for (; it != events.end() && *it == RecordingOutput::Event::SharedIncrement;
       ++it) {
    ++shared;
  }
  EXPECT_EQ(shared, final_result->map_clouds.size());
  // The pose table of that final result: m identities and its poses.
  ASSERT_EQ(f.output.last_pose_table_.size(), m + final_result->poses.size());
  EXPECT_TRUE(f.output.last_pose_table_[m - 1].matrix().isIdentity(0.0));
  EXPECT_TRUE(f.output.last_pose_table_[m].matrix() ==
              final_result->poses[0].matrix());
}

TEST(SlamPipelineSwitch, BothDirectionsInSequence) {
  for (const auto strategy :
       {mslam::SlamStrategy::Odometry, mslam::SlamStrategy::PoseGraph}) {
    LocalizationFixture f(switchConfig(strategy), false);
    f.sampling = true;
    int index = 0;
    const auto run = [&](int count) {
      for (int i = 0; i < count; ++i) {
        f.feed(index++);
      }
    };
    run(kSeeds + 12);
    const std::size_t before_first = f.output.increment_points_;
    ASSERT_TRUE(f.pipeline->setMode(mslam::SlamMode::Localization).switched());
    const auto version1 = f.pipeline->localizer()->map().map().contentVersion();
    const std::size_t points1 =
        f.pipeline->localizer()->map().statistics().points_kept;
    run(6);
    EXPECT_EQ(f.pipeline->localizer()->map().map().contentVersion(), version1);
    ASSERT_TRUE(f.pipeline->setMode(mslam::SlamMode::Mapping).switched());
    f.seed_base = 200;
    run(12);
    const std::size_t published = f.output.increment_points_;
    EXPECT_GT(published, before_first) << toString(strategy);
    ASSERT_TRUE(f.pipeline->setMode(mslam::SlamMode::Localization).switched());
    // The second freeze holds the background and the new segment: not less
    // than the first.
    EXPECT_GE(f.pipeline->localizer()->map().statistics().points_kept, points1);
    EXPECT_GT(f.pipeline->localizer()->map().statistics().points_kept, 0U);
    run(6);
    EXPECT_EQ(f.state(), mslam::LocalizationState::Tracking);
    EXPECT_EQ(f.pipeline->localizer()->counters().lost_scans, 0U);

    const auto &segments = f.pipeline->modeSegments();
    ASSERT_EQ(segments.size(), 4U);
    EXPECT_EQ(segments[0].mode, mslam::SlamMode::Mapping);
    EXPECT_EQ(segments[1].mode, mslam::SlamMode::Localization);
    EXPECT_EQ(segments[2].mode, mslam::SlamMode::Mapping);
    EXPECT_EQ(segments[3].mode, mslam::SlamMode::Localization);
    for (std::size_t i = 1; i < segments.size(); ++i) {
      ASSERT_TRUE(segments[i].start_ns.has_value());
      EXPECT_GT(*segments[i].start_ns, *segments[i - 1].start_ns);
    }
    // One row per scan, strictly increasing stamps, all map-frame.
    const auto &records = f.pipeline->scanRecords();
    EXPECT_EQ(records.size(), static_cast<std::size_t>(index));
    for (std::size_t i = 1; i < records.size(); ++i) {
      EXPECT_GT(records[i].stamp_ns, records[i - 1].stamp_ns);
    }
    // The pose goes on without a break across all three switches: the
    // static room keeps every row within a few centimetres of the first
    // registered one.
    for (std::size_t i = kSeeds; i < records.size(); ++i) {
      EXPECT_LT((records[i].T_odom_scan.translation() -
                 records[kSeeds].T_odom_scan.translation())
                    .norm(),
                0.1)
          << toString(strategy) << " row " << i;
    }
  }
}

TEST(SlamPipelineSwitch, AResetAfterSwitchesBehavesPerMode) {
  // Localization after a switch: a reset leaves it, with the map and the
  // background dropped and the output told.
  {
    LocalizationFixture f(switchConfig(mslam::SlamStrategy::Odometry), false);
    f.sampling = true;
    for (int i = 0; i < kSeeds + 6; ++i) {
      f.feed(i);
    }
    ASSERT_TRUE(f.pipeline->setMode(mslam::SlamMode::Localization).switched());
    f.feed(kSeeds + 6);
    ASSERT_FALSE(f.pipeline->backgroundClouds().empty());
    f.pipeline->reset();
    EXPECT_EQ(f.output.resets_, 1);
    EXPECT_EQ(f.pipeline->localizer(), nullptr);
    EXPECT_EQ(f.pipeline->mode(), mslam::SlamMode::Mapping);
    EXPECT_EQ(f.output.modes_.back(), mslam::SlamMode::Mapping);
    EXPECT_TRUE(f.pipeline->scanRecords().empty());
    EXPECT_EQ(f.pipeline->backgroundKeyframes(), 0U);
    EXPECT_TRUE(f.pipeline->backgroundClouds().empty());
    // (The switch gave the Slam a new map object; f.fine is the old one.)
    ASSERT_EQ(f.pipeline->modeSegments().size(), 1U);
    EXPECT_EQ(f.pipeline->modeSegments()[0].mode, mslam::SlamMode::Mapping);
    // The map is empty and writable: nothing published to freeze.
    EXPECT_TRUE(f.pipeline->setMode(mslam::SlamMode::Localization).refused());
  }
  // Mapping after a switch back: everything goes, the background with it.
  {
    LocalizationFixture f(switchConfig(mslam::SlamStrategy::PoseGraph));
    startTracking(f);
    ASSERT_TRUE(f.pipeline->setMode(mslam::SlamMode::Mapping).switched());
    f.sampling = true;
    f.seed_base = 100;
    for (int i = 7; i < 20; ++i) {
      f.feed(i);
    }
    ASSERT_GT(f.pipeline->backgroundKeyframes(), 0U);
    f.pipeline->reset();
    EXPECT_EQ(f.output.resets_, 1);
    EXPECT_EQ(f.pipeline->backgroundKeyframes(), 0U);
    EXPECT_TRUE(f.pipeline->backgroundClouds().empty());
    EXPECT_TRUE(f.pipeline->scanRecords().empty());
    EXPECT_EQ(mapPoints(*f.fine), 0U);
    ASSERT_EQ(f.pipeline->modeSegments().size(), 1U);
    EXPECT_EQ(f.pipeline->modeSegments()[0].mode, mslam::SlamMode::Mapping);
    // Nothing published to freeze: refused.
    EXPECT_TRUE(f.pipeline->setMode(mslam::SlamMode::Localization).refused());
  }
}

// --- control requests: setPose, the request outcomes and the status
// -----------

mslam::AlignmentHint hintAt(double x, double y, double z = 0.0,
                            double heading = 0.0, double position_sigma = 0.5,
                            double heading_sigma = 0.3) {
  mslam::AlignmentHint hint;
  hint.pose = {x, y, z, heading};
  hint.position_sigma = position_sigma;
  hint.heading_sigma = heading_sigma;
  return hint;
}

// Brings a fixture to each state; returns the next scan index.
int reachState(LocalizationFixture &f, mslam::LocalizationState target) {
  int fed = 0;
  const auto feed = [&](float shift = 0.0F) { f.feed(fed++, shift); };
  switch (target) {
  case mslam::LocalizationState::Initializing:
    feed();
    break;
  case mslam::LocalizationState::Tracking:
    f.script->results.push_back(accepted(smallPose()));
    for (int i = 0; i < 8; ++i) {
      feed();
    }
    break;
  case mslam::LocalizationState::Lost:
    f.script->results.push_back(accepted(smallPose()));
    for (int i = 0; i < 8; ++i) {
      feed();
    }
    feed(5.0F);
    feed(5.0F);
    break;
  case mslam::LocalizationState::WaitingForPose:
    f.script->results.push_back(accepted(smallPose()));
    for (int i = 0; i < 8; ++i) {
      feed();
    }
    while (f.state() != mslam::LocalizationState::WaitingForPose && fed < 60) {
      feed(5.0F);
    }
    break;
  }
  EXPECT_EQ(f.state(), target);
  return fed;
}

TEST(SlamPipelineSetPose, FromEveryStateItStartsANewInitializationAtTheHint) {
  for (const auto state :
       {mslam::LocalizationState::Initializing,
        mslam::LocalizationState::Tracking, mslam::LocalizationState::Lost,
        mslam::LocalizationState::WaitingForPose}) {
    SCOPED_TRACE(std::string(mslam::toString(state)));
    LocalizationFixture f;
    const int fed = reachState(f, state);
    const auto counters = f.pipeline->localizer()->counters();
    const int scans = f.output.scans_;
    const int increments = f.output.increments_;

    const auto outcome =
        f.pipeline->setPose(hintAt(2.0, -1.0, 0.1, 0.7), true, 17);
    EXPECT_EQ(outcome.id, 17U);
    EXPECT_EQ(outcome.kind, mslam::RequestKind::SetPose);
    EXPECT_EQ(outcome.result, mslam::RequestResult::Applied);
    EXPECT_TRUE(outcome.reason.empty());

    const mslam::Localizer &localizer = *f.pipeline->localizer();
    EXPECT_EQ(localizer.state(), mslam::LocalizationState::Initializing);
    ASSERT_EQ(localizer.hints().size(), 1U);
    EXPECT_EQ(localizer.hints()[0].pose.x, 2.0);
    EXPECT_EQ(localizer.hints()[0].pose.heading, 0.7);
    EXPECT_EQ(localizer.hints()[0].position_sigma, 0.5);
    EXPECT_FALSE(localizer.lastGoodPose());
    EXPECT_EQ(localizer.attempts(), 0U);
    EXPECT_EQ(localizer.counters().accepted, counters.accepted); // kept
    EXPECT_EQ(localizer.counters().lost_runs, counters.lost_runs);
    // The pose shown is the new prior; no scan or map was published by it.
    EXPECT_NEAR(f.output.last_pose_[0], 2.0, 1e-12);
    EXPECT_NEAR(f.output.last_pose_[1], -1.0, 1e-12);
    EXPECT_EQ(f.output.scans_, scans);
    EXPECT_EQ(f.output.increments_, increments);

    // The status names the request, as the outcome and as the episode's hint.
    const auto &status = f.pipeline->localizationStatus();
    EXPECT_EQ(status.episode_request_id, 17U);
    EXPECT_EQ(status.last_request.id, 17U);
    EXPECT_EQ(status.last_request.result, mslam::RequestResult::Applied);
    ASSERT_FALSE(f.output.statuses_.empty());
    EXPECT_EQ(f.output.statuses_.back().episode_request_id, 17U);
    EXPECT_EQ(f.output.statuses_.back().state,
              mslam::LocalizationState::Initializing);

    // The run goes on: the window fills and the aligner is asked again.
    f.script->results.push_back(accepted(smallPose()));
    const auto calls = f.script->calls;
    for (int i = fed; i < fed + 6; ++i) {
      f.feed(i);
    }
    EXPECT_EQ(f.script->calls, calls + 1);
    EXPECT_EQ(f.state(), mslam::LocalizationState::Tracking);
    // The episode answers the request until another begins.
    EXPECT_EQ(f.pipeline->localizationStatus().episode_request_id, 17U);
    EXPECT_EQ(f.pipeline->localizationStatus().alignment_reason,
              mslam::AlignmentReason::Accepted);
  }
}

TEST(SlamPipelineSetPose, WithoutZTheCurrentZIsKept) {
  auto config = localizationConfig();
  config.localization.initial_pose.z = 0.75;
  LocalizationFixture f(config);
  f.feed(0);
  ASSERT_EQ(f.state(), mslam::LocalizationState::Initializing);
  // Initializing shows the prior: the hint's z.
  EXPECT_NEAR(f.pipeline->localizer()->output().pose.translation().z(), 0.75,
              1e-12);

  EXPECT_EQ(
      f.pipeline->setPose(hintAt(1.0, 1.0, 5.0), /*has_z=*/false, 1).result,
      mslam::RequestResult::Applied);
  EXPECT_EQ(f.pipeline->localizer()->hints()[0].pose.z, 0.75);
  EXPECT_EQ(
      f.pipeline->setPose(hintAt(1.0, 1.0, 5.0), /*has_z=*/true, 2).result,
      mslam::RequestResult::Applied);
  EXPECT_EQ(f.pipeline->localizer()->hints()[0].pose.z, 5.0);
}

TEST(SlamPipelineSetPose, ItIsRefusedInMappingAndChangesNothing) {
  LocalizationFixture f(localizationConfig(), /*localized_start=*/false);
  ASSERT_EQ(f.pipeline->mode(), mslam::SlamMode::Mapping);
  const auto poses = f.output.pose_updates_;
  const auto outcome = f.pipeline->setPose(hintAt(1.0, 0.0), true, 3);
  EXPECT_EQ(outcome.id, 3U);
  EXPECT_EQ(outcome.result, mslam::RequestResult::Refused);
  EXPECT_NE(outcome.reason.find("localization"), std::string::npos);
  EXPECT_EQ(f.pipeline->mode(), mslam::SlamMode::Mapping);
  EXPECT_EQ(f.output.pose_updates_, poses);
  // The refusal is in the status, with the request id; mapping has no state.
  ASSERT_FALSE(f.output.statuses_.empty());
  const auto &status = f.output.statuses_.back();
  EXPECT_EQ(status.mode, mslam::SlamMode::Mapping);
  EXPECT_EQ(status.last_request.id, 3U);
  EXPECT_EQ(status.last_request.result, mslam::RequestResult::Refused);
  EXPECT_EQ(status.last_request.reason, outcome.reason);
  EXPECT_EQ(status.map_points, 0U);
}

TEST(SlamPipelineSetPose, AHintTheLocalizerRefusesIsRefusedAndChangesNothing) {
  LocalizationFixture f;
  const int fed = reachState(f, mslam::LocalizationState::Tracking);
  (void)fed;
  const auto hints = f.pipeline->localizer()->hints();
  auto bad = hintAt(1.0, 1.0);
  bad.position_sigma = -1.0;
  const auto outcome = f.pipeline->setPose(bad, true, 9);
  EXPECT_EQ(outcome.result, mslam::RequestResult::Refused);
  EXPECT_FALSE(outcome.reason.empty());
  EXPECT_EQ(f.state(), mslam::LocalizationState::Tracking);
  EXPECT_EQ(f.pipeline->localizer()->hints().size(), hints.size());
  EXPECT_EQ(f.pipeline->localizationStatus().episode_request_id, 0U);
  EXPECT_EQ(f.pipeline->localizationStatus().last_request.id, 9U);
}

// preprocessLocalized(): after a setPose from a tracked state the flag "the
// previous scan used the IMU" is still true (only an acceptance and a reset
// clear it), and the window must not be sheared by the stale velocity.
TEST(SlamPipelineLocalization,
     ASetPoseFromTrackingDeskewsTheNextWindowRotationOnly) {
  auto config = localizationConfig();
  config.preprocessor.deskew = true;
  config.preprocessor.deskew_translation = true;
  LocalizationFixture f(config);
  f.script->results.push_back(accepted(smallPose()));
  int fed = 0;
  for (; fed < 9; ++fed) {
    f.feed(fed);
  }
  ASSERT_EQ(f.state(), mslam::LocalizationState::Tracking);
  // Tracking translates once a registered scan went through the IMU path.
  EXPECT_TRUE(f.pipeline->lastDeskewMotion().translate);
  const auto translated = f.pipeline->preprocessStats().scans_translated;
  ASSERT_GT(translated, 0U);

  ASSERT_EQ(f.pipeline->setPose(hintAt(0.0, 0.0), true, 1).result,
            mslam::RequestResult::Applied);
  const auto rotation_only = f.pipeline->preprocessStats().scans_rotation_only;
  f.feed(fed++);
  ASSERT_EQ(f.state(), mslam::LocalizationState::Initializing);
  EXPECT_FALSE(f.pipeline->lastDeskewMotion().translate);
  EXPECT_EQ(f.pipeline->preprocessStats().scans_translated, translated);
  EXPECT_EQ(f.pipeline->preprocessStats().scans_rotation_only,
            rotation_only + 1);
  // Every scan of the window is rotation-only.
  f.feed(fed++);
  EXPECT_FALSE(f.pipeline->lastDeskewMotion().translate);
  EXPECT_EQ(f.pipeline->preprocessStats().scans_translated, translated);
}

TEST(SlamPipelineStatus, OneCallPerLocalizationScanAndOnePerChange) {
  LocalizationFixture f;
  // The start: one status, in localization, Initializing, the map's size.
  ASSERT_EQ(f.output.statuses_.size(), 1U);
  EXPECT_EQ(f.output.statuses_[0].mode, mslam::SlamMode::Localization);
  EXPECT_EQ(f.output.statuses_[0].state,
            mslam::LocalizationState::Initializing);
  EXPECT_GT(f.output.statuses_[0].map_points, 0U);
  EXPECT_GT(f.output.statuses_[0].map_voxels, 0U);
  EXPECT_EQ(f.output.statuses_[0].episode_request_id, 0U);
  EXPECT_EQ(f.output.statuses_[0].last_request.id, 0U);
  EXPECT_FALSE(f.output.statuses_[0].has_alignment);

  f.script->results.push_back(rejected());
  f.script->results.push_back(accepted(smallPose()));
  std::size_t expected = 1;
  for (int i = 0; i < 10; ++i) {
    f.feed(i);
    ++expected;
    ASSERT_EQ(f.output.statuses_.size(), expected) << i;
    EXPECT_EQ(f.output.statuses_.back().state, f.state()) << i;
  }
  ASSERT_EQ(f.state(), mslam::LocalizationState::Tracking);
  const auto &last = f.output.statuses_.back();
  EXPECT_TRUE(last.has_alignment);
  EXPECT_EQ(last.alignment_reason, mslam::AlignmentReason::Accepted);
  EXPECT_NEAR(last.alignment_matched_fraction, 0.9, 1e-12);
  EXPECT_NEAR(last.alignment_rms_m, 0.01, 1e-12);
  EXPECT_TRUE(last.has_tracking_fit);
  EXPECT_GT(last.tracking_matched_fraction, 0.5);
  EXPECT_EQ(last.attempts, f.pipeline->localizer()->attempts());
  EXPECT_EQ(last.map_points,
            f.pipeline->localizer()->map().statistics().points_kept);

  // Lost: the counters follow the Localizer's.
  f.feed(10, 5.0F);
  f.feed(11, 5.0F);
  ASSERT_EQ(f.state(), mslam::LocalizationState::Lost);
  const auto &lost = f.output.statuses_.back();
  EXPECT_EQ(lost.state, mslam::LocalizationState::Lost);
  EXPECT_EQ(lost.lost_runs, 1U);
  EXPECT_GE(lost.lost_scans, 1U);
  EXPECT_GE(lost.longest_lost_run, 1U);

  // A request's end: one status of its own.
  const auto before = f.output.statuses_.size();
  f.pipeline->setPose(hintAt(0.0, 0.0), true, 5);
  EXPECT_EQ(f.output.statuses_.size(), before + 1);
  // A reset: one more, back in mapping with no episode.
  f.pipeline->reset();
  ASSERT_EQ(f.output.statuses_.size(), before + 2);
  EXPECT_EQ(f.output.statuses_.back().mode, mslam::SlamMode::Mapping);
  EXPECT_EQ(f.output.statuses_.back().episode_request_id, 0U);
  EXPECT_FALSE(f.output.statuses_.back().has_alignment);
  EXPECT_FALSE(f.output.statuses_.back().has_tracking_fit);
  EXPECT_EQ(f.output.statuses_.back().map_points, 0U);
  // The request history survives a reset.
  EXPECT_EQ(f.output.statuses_.back().last_request.id, 5U);
}

// --- a reset, in localization too, starts an empty mapping run ---------------

TEST(SlamPipelineReset, InLocalizationItReturnsToAnEmptyMappingRun) {
  LocalizationFixture f;
  f.script->results.push_back(accepted(smallPose()));
  for (int i = 0; i < 6; ++i) {
    f.feed(i);
  }
  ASSERT_EQ(f.state(), mslam::LocalizationState::Tracking);
  ASSERT_FALSE(f.pipeline->scanRecords().empty());
  ASSERT_GT(mapPoints(*f.fine), 0U);
  ASSERT_EQ(f.pipeline->localizationMapPath(), "room.ply");
  const auto statuses = f.output.statuses_.size();
  const int poses = f.output.pose_updates_;

  f.pipeline->reset();
  EXPECT_EQ(f.output.resets_, 1);
  EXPECT_EQ(f.output.clear_maps_, 0); // reset() covers the map
  ASSERT_FALSE(f.output.modes_.empty());
  EXPECT_EQ(f.output.modes_.back(), mslam::SlamMode::Mapping);
  EXPECT_EQ(f.pipeline->mode(), mslam::SlamMode::Mapping);
  EXPECT_EQ(f.pipeline->localizer(), nullptr);
  EXPECT_EQ(mapPoints(*f.fine), 0U);
  EXPECT_TRUE(f.pipeline->scanRecords().empty());
  EXPECT_TRUE(f.pipeline->backgroundClouds().empty());
  EXPECT_EQ(f.pipeline->backgroundKeyframes(), 0U);
  ASSERT_EQ(f.pipeline->modeSegments().size(), 1U);
  EXPECT_EQ(f.pipeline->modeSegments()[0].mode, mslam::SlamMode::Mapping);
  EXPECT_FALSE(f.pipeline->lastScanTracked());
  EXPECT_FALSE(f.pipeline->localizationAcceptedScan());
  EXPECT_FALSE(f.pipeline->localizationConfirmedScan());
  EXPECT_TRUE(f.pipeline->localizationMapPath().empty());
  EXPECT_TRUE(f.pipeline->localizationMapHash().empty());
  EXPECT_EQ(f.output.pose_updates_, poses + 1);
  EXPECT_EQ(f.slam->state().velocity, Eigen::Vector3d::Zero());
  EXPECT_TRUE(
      f.slam->getTransform().isApprox(Eigen::Affine3d::Identity(), 0.0));
  ASSERT_EQ(f.output.statuses_.size(), statuses + 1);
  EXPECT_EQ(f.output.statuses_.back().mode, mslam::SlamMode::Mapping);
  EXPECT_EQ(f.output.statuses_.back().map_points, 0U);
  // Nothing published since: nothing to freeze.
  EXPECT_TRUE(f.pipeline->setMode(mslam::SlamMode::Localization).refused());

  // Scans map again (the map is writable), and the new map can be frozen.
  f.sampling = true;
  f.seed_base = 300;
  const int increments = f.output.increments_;
  for (int i = 6; i < 20; ++i) {
    f.feed(i);
  }
  EXPECT_GT(f.output.increments_, increments);
  EXPECT_GT(mapPoints(*f.fine), 0U);
  EXPECT_FALSE(f.pipeline->scanRecords().empty());
  EXPECT_EQ(f.output.resets_, 1);
  ASSERT_TRUE(f.pipeline->setMode(mslam::SlamMode::Localization).switched());
  EXPECT_EQ(f.output.modes_.back(), mslam::SlamMode::Localization);
}

TEST(SlamPipelineReset, FromEveryLocalizationStateItLeavesLocalization) {
  for (const auto state :
       {mslam::LocalizationState::Initializing,
        mslam::LocalizationState::Tracking, mslam::LocalizationState::Lost,
        mslam::LocalizationState::WaitingForPose}) {
    SCOPED_TRACE(std::string(mslam::toString(state)));
    LocalizationFixture f;
    const int fed = reachState(f, state);
    f.pipeline->setPose(hintAt(0.0, 0.0), true, 5);

    f.pipeline->reset();
    EXPECT_EQ(f.output.resets_, 1);
    EXPECT_EQ(f.pipeline->localizer(), nullptr);
    EXPECT_EQ(f.output.modes_.back(), mslam::SlamMode::Mapping);
    EXPECT_EQ(mapPoints(*f.fine), 0U);
    EXPECT_TRUE(f.pipeline->scanRecords().empty());
    EXPECT_TRUE(f.pipeline->localizationMapPath().empty());
    EXPECT_EQ(f.output.statuses_.back().mode, mslam::SlamMode::Mapping);
    EXPECT_EQ(f.output.statuses_.back().episode_request_id, 0U);
    // The request history survives.
    EXPECT_EQ(f.output.statuses_.back().last_request.id, 5U);

    // The pipeline goes on mapping.
    f.sampling = true;
    f.seed_base = 500;
    for (int i = fed; i < fed + 4; ++i) {
      f.feed(i);
    }
    EXPECT_GT(mapPoints(*f.fine), 0U);
    EXPECT_EQ(f.pipeline->mode(), mslam::SlamMode::Mapping);
  }
}

TEST(SlamPipelineReset, AfterAPoseGraphLocalizationStartItMakesTheBackEnd) {
  LocalizationFixture f(switchConfig(mslam::SlamStrategy::PoseGraph));
  startTracking(f);
  ASSERT_EQ(f.pipeline->backendResult(), nullptr); // none while localizing
  ASSERT_EQ(f.output.graph_status_updates_, 0);

  f.pipeline->reset();
  EXPECT_EQ(f.output.resets_, 1);
  ASSERT_NE(f.pipeline->backendResult(), nullptr);
  EXPECT_EQ(f.output.graph_status_updates_, 1);
  EXPECT_EQ(f.output.last_graph_status_.strategy,
            mslam::SlamStrategy::PoseGraph);
  EXPECT_TRUE(f.pipeline->mapFromOdom().matrix().isIdentity(0.0));

  // Keyframes start at 0: nothing of the background, no seed keyframe.
  f.sampling = true;
  f.seed_base = 700;
  for (int i = 7; i < 30; ++i) {
    f.feed(i);
  }
  f.pipeline->finish();
  ASSERT_FALSE(f.output.keyframe_ids_.empty());
  EXPECT_EQ(f.output.keyframe_ids_.front(), 0U);
  EXPECT_EQ(f.pipeline->backgroundKeyframes(), 0U);
}

TEST(SlamPipelineReset, AStillSensorGetsAnOriginKeyframeAfterAResetFromIt) {
  auto config = switchConfig(mslam::SlamStrategy::PoseGraph);
  config.pose_graph.keyframe_max_interval_s = 0.0;
  LocalizationFixture f(config);
  startTracking(f);
  f.pipeline->reset();

  f.sampling = true;
  f.seed_base = 700;
  for (int i = 7; i < 7 + kSeeds + 1; ++i) {
    f.feed(i);
  }
  ASSERT_EQ(f.output.keyframe_ids_, std::vector<std::uint64_t>{0});
  EXPECT_FALSE(f.output.keyframe_clouds_[0]->empty());
}

TEST(SlamPipelineReset, AModeSwitchForgetsThePendingOriginKeyframe) {
  auto config = switchConfig(mslam::SlamStrategy::PoseGraph);
  config.pose_graph.keyframe_max_interval_s = 0.0;
  LocalizationFixture f(config, /*localized_start=*/false);
  f.sampling = true;
  int index = 0;
  for (; index < kSeeds + 3; ++index) {
    f.feed(index);
  }
  f.pipeline->reset();
  for (const int end = index + 4; index < end; ++index) {
    f.feed(index);
  }
  ASSERT_TRUE(f.pipeline->setMode(mslam::SlamMode::Localization).switched());
  f.feed(index++);
  ASSERT_TRUE(f.pipeline->setMode(mslam::SlamMode::Mapping).switched());

  // The new back end has the background only: nothing of its own is sealed,
  // standing still.
  for (const int end = index + 2 * kSeeds; index < end; ++index) {
    f.feed(index);
  }
  EXPECT_TRUE(f.pipeline->backendResult()->poses.empty());
}

// A viewer that asks before any request must find a status: the mapping start
// publishes one at construction, like the localization start.
void expectOneMappingStatusAtStart(const RecordingOutput &output) {
  ASSERT_EQ(output.statuses_.size(), 1U);
  const auto &status = output.statuses_.front();
  EXPECT_EQ(status.mode, mslam::SlamMode::Mapping);
  EXPECT_EQ(status.last_request.id, 0U);
  EXPECT_TRUE(status.recent_requests.empty());
  EXPECT_EQ(status.episode_request_id, 0U);
  EXPECT_FALSE(status.has_alignment);
  EXPECT_FALSE(status.has_tracking_fit);
  EXPECT_EQ(status.map_points, 0U);
  EXPECT_EQ(status.map_voxels, 0U);
}

TEST(SlamPipelineStatus,
     AMappingStartPublishesOneStatusWithTheOdometryStrategy) {
  Fixture f;
  expectOneMappingStatusAtStart(f.output);
  // Scans do not repeat it, and a reset in mapping keeps it as it is.
  const auto scan = roomScan();
  for (int i = 0; i < mslam::SlamPipeline::kInitScans + 2; ++i) {
    f.pipeline.processScan(scan, {});
  }
  EXPECT_EQ(f.output.statuses_.size(), 1U);
  f.pipeline.reset();
  EXPECT_EQ(f.output.statuses_.size(), 1U);
}

TEST(SlamPipelineStatus, AMappingStartPublishesOneStatusWithThePoseGraph) {
  auto config = testConfig();
  config.strategy = mslam::SlamStrategy::PoseGraph;
  config.pose_graph.synchronous = true;
  Fixture f(config);
  expectOneMappingStatusAtStart(f.output);
  EXPECT_EQ(f.output.graph_status_updates_, 1);
}

TEST(SlamPipelineStatus, ModeRequestsEndAsAppliedNoOpOrRefused) {
  LocalizationFixture f(localizationConfig(), /*localized_start=*/false);
  // Seeding: refused, with the pipeline's reason.
  auto outcome = f.pipeline->applyModeRequest(1, mslam::SlamMode::Localization);
  EXPECT_EQ(outcome.kind, mslam::RequestKind::SetMode);
  EXPECT_EQ(outcome.result, mslam::RequestResult::Refused);
  EXPECT_FALSE(outcome.reason.empty());
  EXPECT_EQ(f.pipeline->mode(), mslam::SlamMode::Mapping);
  // The current mode: a no-op.
  outcome = f.pipeline->applyModeRequest(2, mslam::SlamMode::Mapping);
  EXPECT_EQ(outcome.result, mslam::RequestResult::NoOp);
  EXPECT_TRUE(outcome.reason.empty());

  // Past the seeds: switched.
  f.sampling = true;
  for (int i = 0; i < kSeeds + 3; ++i) {
    f.feed(i);
  }
  outcome = f.pipeline->applyModeRequest(3, mslam::SlamMode::Localization);
  EXPECT_EQ(outcome.result, mslam::RequestResult::Applied);
  EXPECT_EQ(f.pipeline->mode(), mslam::SlamMode::Localization);
  const auto &status = f.output.statuses_.back();
  EXPECT_EQ(status.mode, mslam::SlamMode::Localization);
  EXPECT_EQ(status.state, mslam::LocalizationState::Tracking);
  EXPECT_EQ(status.last_request.id, 3U);
  EXPECT_EQ(status.episode_request_id, 0U); // no hint: the pose is known
  EXPECT_GT(status.map_points, 0U);
  // The three outcomes are in the recent list, oldest first.
  ASSERT_EQ(status.recent_requests.size(), 3U);
  EXPECT_EQ(status.recent_requests[0].id, 1U);
  EXPECT_EQ(status.recent_requests[1].result, mslam::RequestResult::NoOp);
  EXPECT_EQ(status.recent_requests[2].id, 3U);

  // Back to mapping from Tracking: switched; the status says mapping.
  outcome = f.pipeline->applyModeRequest(4, mslam::SlamMode::Mapping);
  EXPECT_EQ(outcome.result, mslam::RequestResult::Applied);
  EXPECT_EQ(f.output.statuses_.back().mode, mslam::SlamMode::Mapping);
  EXPECT_EQ(f.output.statuses_.back().map_points, 0U);
}

TEST(SlamPipelineStatus, ASupersededRequestIsRecordedAndTheListIsBounded) {
  LocalizationFixture f;
  f.pipeline->noteSuperseded(4, mslam::RequestKind::SetPose);
  const auto &status = f.pipeline->localizationStatus();
  ASSERT_EQ(status.recent_requests.size(), 1U);
  EXPECT_EQ(status.recent_requests[0].id, 4U);
  EXPECT_EQ(status.recent_requests[0].kind, mslam::RequestKind::SetPose);
  EXPECT_EQ(status.recent_requests[0].result, mslam::RequestResult::Superseded);
  EXPECT_EQ(status.last_request.id, 4U);

  for (std::uint64_t id = 5; id < 5 + 20; ++id) {
    f.pipeline->noteSuperseded(id, mslam::RequestKind::SetMode);
  }
  ASSERT_EQ(status.recent_requests.size(),
            mslam::LocalizationStatus::kRecentRequests);
  EXPECT_EQ(status.recent_requests.back().id, 24U);
  EXPECT_EQ(status.recent_requests.front().id,
            24U - mslam::LocalizationStatus::kRecentRequests + 1);
}

// --- control requests through the live loop
// ------------------------------------

// A localization pipeline driven by a SlamRunner on a thread. Scans and IMU
// samples come through FakeSensors, one scan at a time (the sensor input keeps
// only the newest). `on_scan` is the runner's before_scan seam: it runs on the
// loop thread right before the requests pending for that scan are applied.
struct LocalizedRunner {
  explicit LocalizedRunner(std::function<void(std::size_t)> on_scan = {},
                           bool start_thread = true)
      : on_scan_(std::move(on_scan)) {
    lf.script->results.push_back(accepted(smallPose()));
    sensors = std::make_shared<FakeSensors>();
    mslam::SlamRunnerOptions options;
    options.before_scan = [this](std::size_t next) {
      if (on_scan_) {
        on_scan_(next);
      }
    };
    runner = std::make_unique<mslam::SlamRunner>(
        *lf.pipeline, sensors, sensors, lf.config, silentLogger(), options);
    if (start_thread) {
      start();
    }
  }
  ~LocalizedRunner() { join(); }

  void start() {
    thread = std::thread([this] { runner->run(stop); });
    while (!sensors->hasScanCallback()) {
      std::this_thread::sleep_for(1ms);
    }
  }
  void join() {
    stop.store(true);
    if (thread.joinable()) {
      thread.join();
    }
  }

  /// Scan @p index with its IMU samples, as the live sensors deliver them;
  /// returns once the loop has finished it.
  void feed(int index) {
    const auto scan = timedRoomScan(index);
    const std::uint64_t t_end = scan.header.timestamp + kScanPeriodNs;
    while (lf.next_imu <= t_end + 3 * kImuPeriodNs) {
      sensors->pushImu(stationaryImu(lf.next_imu));
      lf.next_imu += kImuPeriodNs;
    }
    sensors->pushScan(scan);
    ASSERT_TRUE(lf.output.waitFor(
        [&](const RecordingOutput &o) { return o.scans_ >= index + 1; }));
  }

  /// The first status that ended request @p id (waits for it).
  std::optional<mslam::LocalizationStatus> statusOf(std::uint64_t id) {
    std::optional<mslam::LocalizationStatus> found;
    EXPECT_TRUE(lf.output.waitFor([&](const RecordingOutput &o) {
      for (const auto &status : o.statuses_) {
        if (status.last_request.id == id) {
          found = status;
          return true;
        }
      }
      return false;
    })) << "request "
        << id;
    return found;
  }

  std::function<void(std::size_t)> on_scan_;
  LocalizationFixture lf;
  std::shared_ptr<FakeSensors> sensors;
  std::unique_ptr<mslam::SlamRunner> runner;
  std::atomic<bool> stop{false};
  std::thread thread;
};

LocalizedRunner *g_runner =
    nullptr; // the seam's handle, set after construction

TEST(SlamRunnerRequests, IdsComeFromOneCounterAndAreReturnedAtOnce) {
  LocalizedRunner r({}, /*start_thread=*/false); // the loop is not even running
  const auto a = r.runner->requestSetPose(hintAt(0.0, 0.0), true);
  const auto b = r.runner->requestSetMode(mslam::SlamMode::Mapping);
  const auto c = r.runner->requestSetPose(hintAt(1.0, 0.0), false);
  EXPECT_EQ(a, 1U);
  EXPECT_EQ(b, 2U);
  EXPECT_EQ(c, 3U);
}

TEST(SlamRunnerRequests, TheModeSwitchIsUnavailableWithoutTheImuOrTheLidar) {
  {
    Fixture f(imuConfig());
    auto sensor_ptr = std::make_shared<FakeSensors>();
    mslam::SlamRunner runner(f.pipeline, sensor_ptr, sensor_ptr, f.config,
                             silentLogger());
    EXPECT_FALSE(runner.modeSwitchUnavailable());
  }
  {
    Fixture f(testConfig()); // no IMU
    auto sensor_ptr = std::make_shared<FakeSensors>();
    mslam::SlamRunner runner(f.pipeline, sensor_ptr, sensor_ptr, f.config,
                             silentLogger());
    ASSERT_TRUE(runner.modeSwitchUnavailable());
    EXPECT_NE(runner.modeSwitchUnavailable()->find("IMU"), std::string::npos);
  }
  {
    auto config = imuConfig();
    config.with_lidar = false;
    Fixture f(config);
    auto sensor_ptr = std::make_shared<FakeSensors>();
    mslam::SlamRunner runner(f.pipeline, sensor_ptr, sensor_ptr, f.config,
                             silentLogger());
    EXPECT_TRUE(runner.modeSwitchUnavailable());
  }
}

TEST(SlamRunnerRequests, TheLatestOfAKindWinsAndTheOthersAreSuperseded) {
  std::vector<std::uint64_t> pose_ids;
  std::size_t calls = 0;
  LocalizedRunner r([&](std::size_t next) {
    ++calls;
    if (next == 2) {
      // 70 requests: more than the runner remembers superseded ones.
      for (int i = 0; i < 70; ++i) {
        pose_ids.push_back(
            g_runner->runner->requestSetPose(hintAt(i, 0.0), true));
      }
    }
  });
  g_runner = &r;
  r.feed(0);
  r.feed(1);
  r.join();
  ASSERT_EQ(pose_ids.size(), 70U);
  EXPECT_EQ(calls, 2U);

  // The last one ran, at its hint; the first 69 never did.
  const auto last = r.statusOf(pose_ids.back());
  ASSERT_TRUE(last);
  EXPECT_EQ(last->last_request.result, mslam::RequestResult::Applied);
  EXPECT_EQ(last->episode_request_id, pose_ids.back());
  ASSERT_EQ(r.lf.pipeline->localizer()->hints().size(), 1U);
  EXPECT_EQ(r.lf.pipeline->localizer()->hints()[0].pose.x, 69.0);
  // The newest superseded ones are in the status before it, oldest first, and
  // the list never grows past its bound.
  const auto &recent = r.lf.pipeline->localizationStatus().recent_requests;
  EXPECT_LE(recent.size(), mslam::LocalizationStatus::kRecentRequests);
  ASSERT_GE(recent.size(), 2U);
  EXPECT_EQ(recent.back().id, pose_ids.back());
  EXPECT_EQ(recent[recent.size() - 2].id, pose_ids[68]);
  EXPECT_EQ(recent[recent.size() - 2].result, mslam::RequestResult::Superseded);
  for (const auto &outcome : recent) {
    EXPECT_EQ(outcome.kind, mslam::RequestKind::SetPose);
  }
}

TEST(SlamRunnerRequests, TheModeIsAppliedBeforeThePose) {
  std::uint64_t pose_id = 0;
  std::uint64_t mode_id = 0;
  LocalizedRunner r([&](std::size_t next) {
    if (next == 9) {
      // The pose first, the mode second: the order of the calls is not the
      // order of the application.
      pose_id = g_runner->runner->requestSetPose(hintAt(1.0, 0.0), true);
      mode_id = g_runner->runner->requestSetMode(mslam::SlamMode::Mapping);
    }
  });
  g_runner = &r;
  for (int i = 0; i < 8; ++i) {
    r.feed(i);
  }
  ASSERT_EQ(r.lf.state(), mslam::LocalizationState::Tracking);
  r.feed(8); // the hook ran before this scan
  r.join();
  ASSERT_NE(pose_id, 0U);
  ASSERT_NE(mode_id, 0U);

  // Mode first: it switched to mapping (from Tracking), and the pose, meeting
  // mapping, was refused. In the other order the pose would have gone back to
  // Initializing and the mode would have been refused.
  const auto &recent = r.lf.pipeline->localizationStatus().recent_requests;
  ASSERT_GE(recent.size(), 2U);
  const auto &first = recent[recent.size() - 2];
  const auto &second = recent[recent.size() - 1];
  EXPECT_EQ(first.id, mode_id);
  EXPECT_EQ(first.result, mslam::RequestResult::Applied);
  EXPECT_EQ(second.id, pose_id);
  EXPECT_EQ(second.result, mslam::RequestResult::Refused);
  EXPECT_EQ(r.lf.pipeline->mode(), mslam::SlamMode::Mapping);
}

TEST(SlamRunnerRequests, ARequestMadeInTheSeamIsAppliedBeforeThatScan) {
  std::uint64_t id = 0;
  std::vector<std::size_t> seen;
  LocalizedRunner r([&](std::size_t next) {
    seen.push_back(next);
    if (next == 5) {
      id = g_runner->runner->requestSetPose(hintAt(0.5, 0.5), true);
    }
  });
  g_runner = &r;
  for (int i = 0; i < 6; ++i) {
    r.feed(i);
  }
  r.join();
  EXPECT_EQ(seen, (std::vector<std::size_t>{1, 2, 3, 4, 5, 6}));
  EXPECT_EQ(r.runner->processedScans(), 6U);

  // The status stream: the start, then one per scan; the request's end comes
  // after the 4 scans before scan 5 and before scan 5's own status.
  std::lock_guard lock(r.lf.output.mutex_);
  const auto &statuses = r.lf.output.statuses_;
  std::size_t index = 0;
  while (index < statuses.size() && statuses[index].last_request.id != id) {
    ++index;
  }
  ASSERT_LT(index, statuses.size());
  EXPECT_EQ(index, 5U); // start + scans 1..4
  EXPECT_EQ(statuses[index].last_request.result, mslam::RequestResult::Applied);
  EXPECT_EQ(statuses[index].state, mslam::LocalizationState::Initializing);
}

TEST(SlamRunnerRequests, ARequestIsAppliedWithoutStoppingProcessing) {
  LocalizedRunner r;
  r.feed(0);
  ASSERT_TRUE(r.runner->isRunning());
  const auto id = r.runner->requestSetPose(hintAt(1.0, 2.0), true);
  const auto status = r.statusOf(id);
  ASSERT_TRUE(status);
  EXPECT_EQ(status->last_request.result, mslam::RequestResult::Applied);
  EXPECT_TRUE(r.runner->isRunning());
  // The loop goes on with the next scan.
  r.feed(1);
  EXPECT_EQ(r.runner->processedScans(), 2U);
  r.join();
  EXPECT_EQ(r.lf.pipeline->localizer()->hints()[0].pose.x, 1.0);
}

TEST(SlamRunnerRequests, ARequestIsAppliedWhileProcessingIsStopped) {
  LocalizedRunner r;
  r.feed(0);
  r.runner->stopProcessing();
  ASSERT_FALSE(r.runner->isRunning());
  const auto pose_id = r.runner->requestSetPose(hintAt(3.0, 0.0), true);
  const auto mode_id = r.runner->requestSetMode(mslam::SlamMode::Localization);
  ASSERT_TRUE(r.statusOf(pose_id));
  const auto mode_status = r.statusOf(mode_id);
  ASSERT_TRUE(mode_status);
  EXPECT_EQ(mode_status->last_request.result, mslam::RequestResult::NoOp);
  // Still stopped: applying a request neither started nor stopped anything, and
  // no scan was taken meanwhile.
  EXPECT_FALSE(r.runner->isRunning());
  EXPECT_EQ(r.runner->processedScans(), 1U);
  r.join();
  EXPECT_EQ(r.lf.pipeline->localizer()->hints()[0].pose.x, 3.0);
}

TEST(SlamRunnerRequests, ARequestRacesFreelyWithScanProcessing) {
  // Under a thread sanitizer: requests from another thread while the loop
  // processes scans must neither race nor deadlock.
  LocalizedRunner r;
  std::atomic<bool> asking{true};
  std::thread asker([&] {
    int i = 0;
    while (asking.load()) {
      r.runner->requestSetPose(hintAt(i++ % 5, 0.0), (i % 2) == 0);
      r.runner->requestSetMode(mslam::SlamMode::Localization);
      std::this_thread::sleep_for(1ms);
    }
  });
  for (int i = 0; i < 12; ++i) {
    r.feed(i);
  }
  asking.store(false);
  asker.join();
  r.join();
  EXPECT_EQ(r.runner->processedScans(), 12U);
}

// --- the graph and the description of a saved run ----------------------------

// Every keyframe is the pose of its opening scan's row and has a view; ids and
// edges are consistent.
void expectGraphFitsTheRows(const mslam::SlamPipeline &pipeline) {
  const mslam::RunGraph graph = pipeline.runGraph();
  const auto rows = mslam::resolveTrajectory(pipeline.scanRecords(),
                                             pipeline.backendResult().get());
  for (std::size_t k = 0; k < graph.keyframes.size(); ++k) {
    const auto &keyframe = graph.keyframes[k];
    ASSERT_NE(keyframe.view, nullptr) << k;
    EXPECT_FALSE(keyframe.view->empty()) << k;
    const auto row = std::find_if(rows.begin(), rows.end(),
                                  [&keyframe](const mslam::StampedPose &pose) {
                                    return pose.stamp_ns == keyframe.stamp_ns;
                                  });
    ASSERT_NE(row, rows.end()) << k;
    EXPECT_LT((row->pose.matrix() - keyframe.pose.matrix()).norm(), 1e-9) << k;
  }
  for (const auto &edge : graph.edges) {
    EXPECT_LT(edge.from, edge.to);
    EXPECT_LT(edge.to, graph.keyframes.size());
  }
}

std::size_t odometryEdges(const mslam::RunGraph &graph) {
  return static_cast<std::size_t>(std::ranges::count(
      graph.edges, mslam::EdgeKind::Odometry, &mslam::PoseEdge::kind));
}

TEST(SlamPipelineRunGraph, KeepsTheKeyframesOfEveryMappingSegment) {
  auto config = switchConfig(mslam::SlamStrategy::PoseGraph);
  config.pose_graph.keyframe_max_interval_s = 0.5;
  LocalizationFixture f(config, false);
  f.sampling = true;
  int index = 0;
  const auto run = [&](int count) {
    for (int i = 0; i < count; ++i) {
      f.feed(index++);
    }
  };
  run(kSeeds + 20);
  ASSERT_TRUE(f.pipeline->setMode(mslam::SlamMode::Localization).switched());
  const mslam::RunGraph first = f.pipeline->runGraph();
  ASSERT_GE(first.keyframes.size(), 3U);
  EXPECT_EQ(odometryEdges(first), first.keyframes.size() - 1);
  expectGraphFitsTheRows(*f.pipeline);
  run(6);
  EXPECT_EQ(f.pipeline->runGraph().keyframes.size(), first.keyframes.size());

  ASSERT_TRUE(f.pipeline->setMode(mslam::SlamMode::Mapping).switched());
  f.seed_base = 200;
  run(20);
  f.pipeline->finish();
  const mslam::RunGraph both = f.pipeline->runGraph();
  const std::size_t n = first.keyframes.size();
  ASSERT_GE(both.keyframes.size(), n + 3);
  // No edge joins the segments, and the second one's ids go on.
  EXPECT_EQ(odometryEdges(both), both.keyframes.size() - 2);
  for (const auto &edge : both.edges) {
    EXPECT_EQ(edge.from < n, edge.to < n);
  }
  // The second segment's edges follow the first's.
  EXPECT_EQ(both.edges[first.edges.size()].from, n);
  EXPECT_EQ(both.edges[first.edges.size()].to, n + 1);
  for (std::size_t k = 1; k < both.keyframes.size(); ++k) {
    EXPECT_GT(both.keyframes[k].stamp_ns, both.keyframes[k - 1].stamp_ns);
  }
  expectGraphFitsTheRows(*f.pipeline);
  const auto tum = mslam::describeTumExport(f.config, "", *f.pipeline);
  EXPECT_EQ(tum.keyframes, both.keyframes.size());

  f.pipeline->reset();
  EXPECT_TRUE(f.pipeline->runGraph().keyframes.empty());
  EXPECT_TRUE(f.pipeline->runGraph().edges.empty());
}

TEST(SlamPipelineRunGraph, AResetOfALocalizationStartNamesNoMap) {
  for (const bool switched : {false, true}) {
    SCOPED_TRACE(switched ? "after a switch to mapping" : "while localizing");
    LocalizationFixture f(switchConfig(mslam::SlamStrategy::Odometry));
    startTracking(f);

    const auto before =
        mslam::collectRun(*f.pipeline, f.config,
                          {.path = "c.jsonc", .text = {}, .overrides = {}}, {})
            .value();
    ASSERT_TRUE(before.info.loaded_map);
    EXPECT_EQ(before.info.loaded_map->path, "room.ply");
    EXPECT_TRUE(before.info.map_frame);
    EXPECT_FALSE(before.has_map); // no mapping segment

    if (switched) {
      ASSERT_TRUE(f.pipeline->setMode(mslam::SlamMode::Mapping).switched());
    }
    f.pipeline->reset();
    f.sampling = true;
    f.seed_base = 900;
    f.feed(7);
    const auto run =
        mslam::collectRun(*f.pipeline, f.config,
                          {.path = "c.jsonc", .text = {}, .overrides = {}}, {})
            .value();
    EXPECT_FALSE(run.info.loaded_map);
    EXPECT_FALSE(run.info.map_frame);
    EXPECT_TRUE(run.has_map);
    std::string header;
    for (const auto &line : mslam::tumHeaderLines(run.tum)) {
      header += line + '\n';
    }
    EXPECT_NE(header.find("# frame = odom"), std::string::npos) << header;
    EXPECT_EQ(header.find("room.ply"), std::string::npos) << header;
    EXPECT_EQ(std::count(run.map_comments.begin(), run.map_comments.end(),
                         "mslam frame = odom"),
              1);
  }
}

// --- The run so far ---------------------------------------------------------

std::shared_ptr<const msensor::CameraFrame> frameInScan(int index);

void expectSamePoints(
    const std::vector<std::shared_ptr<const mslam::PointCloud>> &snapshot,
    std::span<const mslam::PointCloud> published) {
  mslam::PointCloud a;
  mslam::PointCloud b;
  for (const auto &cloud : snapshot) {
    a.insert(a.end(), cloud->begin(), cloud->end());
  }
  for (const auto &cloud : published) {
    b.insert(b.end(), cloud.begin(), cloud.end());
  }
  ASSERT_EQ(a.size(), b.size());
  ASSERT_FALSE(a.empty());
  for (std::size_t i = 0; i < a.size(); ++i) {
    ASSERT_TRUE(a[i].x == b[i].x && a[i].y == b[i].y && a[i].z == b[i].z) << i;
  }
}

std::span<const mslam::PointCloud> publishedMap(const RecordingOutput &output) {
  return std::span(output.increment_clouds_)
      .subspan(output.increments_at_last_clear_);
}

// snapshot() is what finish() leaves: the rows, the graph and, unless
// @p map_is_published is false, the map the output holds then.
void expectSnapshotIsTheFinishedRun(LocalizationFixture &f,
                                    bool map_is_published = true) {
  const auto snapshot = f.pipeline->snapshot();
  ASSERT_TRUE(snapshot);
  const std::size_t loops = f.pipeline->backendResult()
                                ? f.pipeline->backendResult()->stats.loop_edges
                                : 0;
  f.pipeline->finish();
  const auto result = f.pipeline->backendResult();
  // Else the two may differ.
  ASSERT_EQ(result ? result->stats.loop_edges : 0, loops);
  if (map_is_published) {
    expectSamePoints(snapshot->map, publishedMap(f.output));
  }

  const auto rows =
      mslam::resolveTrajectory(f.pipeline->scanRecords(), result.get());
  ASSERT_EQ(snapshot->trajectory.size(), rows.size());
  for (std::size_t i = 0; i < rows.size(); ++i) {
    EXPECT_EQ(snapshot->trajectory[i].stamp_ns, rows[i].stamp_ns) << i;
    EXPECT_TRUE(snapshot->trajectory[i].pose.matrix() == rows[i].pose.matrix())
        << i;
  }
  const mslam::RunGraph graph = f.pipeline->runGraph();
  ASSERT_EQ(snapshot->graph.keyframes.size(), graph.keyframes.size());
  for (std::size_t k = 0; k < graph.keyframes.size(); ++k) {
    const auto &a = snapshot->graph.keyframes[k];
    const auto &b = graph.keyframes[k];
    EXPECT_EQ(a.stamp_ns, b.stamp_ns) << k;
    EXPECT_TRUE(a.pose.matrix() == b.pose.matrix()) << k;
    EXPECT_EQ(a.view->size(), b.view->size()) << k;
    EXPECT_EQ(a.image, b.image) << k;
  }
  ASSERT_EQ(snapshot->graph.edges.size(), graph.edges.size());
  for (std::size_t e = 0; e < graph.edges.size(); ++e) {
    EXPECT_EQ(snapshot->graph.edges[e].from, graph.edges[e].from) << e;
    EXPECT_EQ(snapshot->graph.edges[e].to, graph.edges[e].to) << e;
  }
}

TEST(SlamPipelineSnapshot, IsTheFinishedRunInEveryState) {
  for (const auto strategy :
       {mslam::SlamStrategy::Odometry, mslam::SlamStrategy::PoseGraph}) {
    SCOPED_TRACE(toString(strategy));
    const bool pose_graph = strategy == mslam::SlamStrategy::PoseGraph;
    auto config = switchConfig(strategy);
    config.pose_graph.keyframe_max_interval_s = 0.5;
    // In a still room every keyframe would close a loop, the open one too.
    config.pose_graph.loop_min_separation = 1000;
    LocalizationFixture f(config, false);
    f.sampling = true;
    int index = 0;
    const auto run = [&](int count) {
      for (int i = 0; i < count; ++i, ++index) {
        f.pipeline->pushFrame(frameInScan(index));
        f.feed(index);
      }
    };
    const auto check = [&](const char *state) {
      SCOPED_TRACE(state);
      expectSnapshotIsTheFinishedRun(f);
    };
    run(5);
    check("seeding");
    run(kSeeds + 20);
    check("mapping");

    run(3);
    ASSERT_TRUE(f.pipeline->setMode(mslam::SlamMode::Localization).switched());
    run(4);
    {
      SCOPED_TRACE("localizing after a switch");
      // With the pose graph the switch did not send the frozen map again.
      expectSnapshotIsTheFinishedRun(f, !pose_graph);
      EXPECT_EQ(f.pipeline->snapshot()->map, f.pipeline->backgroundClouds());
    }

    ASSERT_TRUE(f.pipeline->setMode(mslam::SlamMode::Mapping).switched());
    f.seed_base = 200;
    run(12);
    check("mapping again");

    f.pipeline->reset();
    EXPECT_TRUE(f.pipeline->snapshot()->trajectory.empty());
    EXPECT_TRUE(f.pipeline->snapshot()->graph.keyframes.empty());
    EXPECT_TRUE(f.pipeline->snapshot()->map.empty());
    run(12);
    check("after a reset");
  }
}

TEST(SlamPipelineSnapshot, ALocalizationStartHasTheLoadedMap) {
  for (const auto strategy :
       {mslam::SlamStrategy::Odometry, mslam::SlamStrategy::PoseGraph}) {
    SCOPED_TRACE(toString(strategy));
    auto config = switchConfig(strategy);
    LocalizationFixture f(config);
    startTracking(f);
    expectSnapshotIsTheFinishedRun(f);
  }
}

// --- Saves in the live loop -------------------------------------------------

// The live loop with a save point the test holds: it wants a save once `wanted`
// is set, takes it when `behind` is clear, and notes what there was to take.
struct SaveLoop {
  SaveLoop() {
    mslam::SlamRunnerOptions options;
    options.before_scan = [this](std::size_t next) {
      if (next == ask_before) {
        wanted = true;
      }
    };
    options.save_point = [this](const mslam::SlamPipeline &pipeline) {
      const bool taken = !wanted || !behind;
      if (wanted && taken) {
        wanted = false;
        taken_records = pipeline.scanRecords().size();
      }
      if (save_then_reset.exchange(false)) {
        wanted = true;
        runner->requestReset();
      }
      return taken;
    };
    sensors = std::make_shared<FakeSensors>();
    runner = std::make_unique<mslam::SlamRunner>(f.pipeline, sensors, sensors,
                                                 f.config, silentLogger(),
                                                 std::move(options));
    thread = std::thread([this] { runner->run(stop); });
    while (!sensors->hasScanCallback()) {
      std::this_thread::sleep_for(1ms);
    }
  }
  ~SaveLoop() {
    stop.store(true);
    thread.join();
  }
  void feed(int expected_scans) {
    sensors->pushScan(roomScan());
    ASSERT_TRUE(f.output.waitFor(
        [&](const RecordingOutput &o) { return o.scans_ >= expected_scans; }));
  }

  Fixture f;
  std::size_t ask_before = 0; ///< set before the first scan
  std::atomic<bool> wanted{false};
  std::atomic<bool> behind{false};
  std::atomic<std::size_t> taken_records{1000}; ///< none taken yet
  /// Asks for a save, then a Reset, inside the next call.
  std::atomic<bool> save_then_reset{false};
  std::shared_ptr<FakeSensors> sensors;
  std::unique_ptr<mslam::SlamRunner> runner;
  std::atomic<bool> stop{false};
  std::thread thread;
};

TEST(SlamRunnerRequests, ASaveAskedForInTheSeamIsTakenBeforeThatScan) {
  SaveLoop loop;
  loop.ask_before = 3;
  for (int i = 1; i <= 4; ++i) {
    loop.feed(i);
  }
  EXPECT_EQ(loop.taken_records, 2U);
}

TEST(SlamRunnerRequests, AResetWaitsForTheSaveBeforeIt) {
  for (const bool stopped : {false, true}) {
    SCOPED_TRACE(stopped);
    SaveLoop loop;
    loop.feed(1);
    loop.feed(2);
    loop.behind = true;
    loop.wanted = true;
    loop.runner->requestReset();
    const auto id = loop.runner->requestSetPose(hintAt(0.0, 0.0), true);
    if (!stopped) {
      loop.runner->startProcessing();
    }
    loop.sensors->pushScan(roomScan());
    std::this_thread::sleep_for(100ms);
    {
      std::lock_guard lock(loop.f.output.mutex_);
      EXPECT_EQ(loop.f.output.resets_, 0);
      EXPECT_EQ(loop.f.output.scans_, 2);
      for (const auto &status : loop.f.output.statuses_) {
        EXPECT_NE(status.last_request.id, id);
      }
    }
    loop.behind = false;
    ASSERT_TRUE(loop.f.output.waitFor([&](const RecordingOutput &o) {
      return o.resets_ == 1 && !o.statuses_.empty() &&
             o.statuses_.back().last_request.id == id &&
             o.scans_ == (stopped ? 2 : 3);
    }));
    EXPECT_EQ(loop.taken_records, 2U); // the run before the Reset
  }
}

// Save, then Reset, both asked for while the loop is inside the save point,
// which had nothing to take: the Reset waits for the next pass.
TEST(SlamRunnerRequests, AResetAskedForAfterASaveNeverOvertakesIt) {
  SaveLoop loop;
  loop.feed(1);
  loop.feed(2);
  loop.runner->stopProcessing();
  std::this_thread::sleep_for(30ms); // past the last scan's save points
  loop.save_then_reset = true;
  ASSERT_TRUE(loop.f.output.waitFor(
      [](const RecordingOutput &o) { return o.resets_ == 1; }));
  EXPECT_EQ(loop.taken_records, 2U);
}

// --- Camera frames -----------------------------------------------------------

// A frame taken half way through scan @p index; its byte is the index.
std::shared_ptr<const msensor::CameraFrame> frameInScan(int index) {
  auto frame = std::make_shared<msensor::CameraFrame>();
  frame->header.timestamp =
      timedRoomScan(index).header.timestamp + kScanPeriodNs / 2;
  frame->jpeg = {static_cast<std::uint8_t>(index)};
  return frame;
}

// The image of each keyframe is the frame of its opening scan (no rotation, so
// the earliest of the keyframe's frames).
void expectImagesOfTheOpeningScans(const mslam::RunGraph &graph) {
  for (std::size_t k = 0; k < graph.keyframes.size(); ++k) {
    const auto &keyframe = graph.keyframes[k];
    ASSERT_NE(keyframe.image, nullptr) << k;
    EXPECT_EQ(static_cast<std::int64_t>(keyframe.image->header.timestamp),
              keyframe.stamp_ns - static_cast<std::int64_t>(kScanPeriodNs / 2))
        << k;
  }
}

TEST(SlamPipelineImages, FramesBecomeTheImagesOfTheirKeyframesAndMoveNothing) {
  auto config = switchConfig(mslam::SlamStrategy::PoseGraph);
  config.pose_graph.keyframe_max_interval_s = 0.5;
  LocalizationFixture f(config, false);
  LocalizationFixture plain(config, false);
  f.sampling = plain.sampling = true;
  int index = 0;
  const auto run = [&](int count) {
    for (int i = 0; i < count; ++i, ++index) {
      f.pipeline->pushFrame(frameInScan(index));
      f.feed(index);
      plain.feed(index);
    }
  };
  const auto expectSamePoses = [&] {
    ASSERT_EQ(f.pipeline->scanRecords().size(),
              plain.pipeline->scanRecords().size());
    for (std::size_t i = 0; i < f.pipeline->scanRecords().size(); ++i) {
      EXPECT_EQ(f.pipeline->scanRecords()[i].T_odom_scan.matrix(),
                plain.pipeline->scanRecords()[i].T_odom_scan.matrix())
          << i;
    }
    EXPECT_EQ(f.slam->getPose(), plain.slam->getPose());
  };
  const auto switchBoth = [&](mslam::SlamMode mode) {
    ASSERT_TRUE(f.pipeline->setMode(mode).switched());
    ASSERT_TRUE(plain.pipeline->setMode(mode).switched());
  };

  run(kSeeds + 20);
  switchBoth(mslam::SlamMode::Localization);
  const std::size_t first = f.pipeline->runGraph().keyframes.size();
  ASSERT_GE(first, 3U);
  const std::size_t inside = f.pipeline->keyframeImages().counts().inside;
  run(6); // localizing: inside the run, images of no keyframe
  EXPECT_EQ(f.pipeline->keyframeImages().counts().inside, inside + 6);
  expectImagesOfTheOpeningScans(f.pipeline->runGraph());
  switchBoth(mslam::SlamMode::Mapping);
  run(20);
  f.pipeline->finish();
  plain.pipeline->finish();
  const mslam::RunGraph both = f.pipeline->runGraph();
  ASSERT_GE(both.keyframes.size(), first + 3);
  expectImagesOfTheOpeningScans(both);
  EXPECT_EQ(f.pipeline->keyframeImages().counts().outside, 0U);
  for (const auto &keyframe : plain.pipeline->runGraph().keyframes) {
    EXPECT_EQ(keyframe.image, nullptr);
  }
  expectSamePoses();

  f.pipeline->reset();
  plain.pipeline->reset();
  EXPECT_EQ(f.pipeline->keyframeImages().counts().frames, 0U);
  for (int i = 0; i < 12; ++i, ++index) {
    f.feed(index);
    plain.feed(index);
  }
  f.pipeline->finish();
  plain.pipeline->finish();
  const mslam::RunGraph after = f.pipeline->runGraph();
  ASSERT_FALSE(after.keyframes.empty());
  for (const auto &keyframe : after.keyframes) {
    EXPECT_EQ(keyframe.image, nullptr);
  }
  expectSamePoses();
}

TEST(SlamPipelineImages, TheFrameOfAStillScanIsPreferred) {
  auto config = switchConfig(mslam::SlamStrategy::PoseGraph);
  LocalizationFixture f(config, false);
  // The seed scans are one keyframe. The gyro turns until scan 4's samples,
  // which end inside scan 5.
  for (int i = 0; i < kSeeds; ++i) {
    f.pipeline->pushFrame(frameInScan(i));
    f.feed(i, 0.0F, i < 5 ? 0.5F : 0.0F);
  }
  f.pipeline->finish();
  const mslam::RunGraph graph = f.pipeline->runGraph();
  ASSERT_EQ(graph.keyframes.size(), 1U);
  ASSERT_NE(graph.keyframes[0].image, nullptr);
  EXPECT_EQ(graph.keyframes[0].image->jpeg.front(), 6);
}

mslam::SlamConfiguration cameraConfig() {
  auto config = imuConfig();
  const auto pose_graph = poseGraphConfig();
  config.strategy = pose_graph.strategy;
  config.pose_graph = pose_graph.pose_graph;
  config.pose_graph.mini_map_voxel_size = config.map_parameters.resolution;
  config.pose_graph.max_points_per_voxel =
      config.map_parameters.max_points_per_voxel;
  return config;
}

// The live loop with a camera topic.
struct CameraLoop {
  explicit CameraLoop(
      std::function<void(std::size_t)> before_scan = nullptr,
      std::function<bool(const mslam::SlamPipeline &)> save_point = nullptr) {
    mslam::SlamRunnerOptions options;
    options.camera = camera.subscribe(64);
    subscription = options.camera;
    options.before_scan = std::move(before_scan);
    options.save_point = std::move(save_point);
    options.max_imu_wait = 10s;
    sensors = std::make_shared<FakeSensors>();
    runner = std::make_unique<mslam::SlamRunner>(f.pipeline, sensors, sensors,
                                                 f.config, silentLogger(),
                                                 std::move(options));
    thread = std::thread([this] { runner->run(stop); });
    while (!sensors->hasScanCallback()) {
      std::this_thread::sleep_for(1ms);
    }
  }
  ~CameraLoop() { join(); }

  void join() {
    stop.store(true);
    if (thread.joinable()) {
      thread.join();
    }
  }
  void publish(int index) { camera.publish(*frameInScan(index)); }
  void pushImuThrough(int index) {
    const auto end = timedRoomScan(index).header.timestamp + kScanPeriodNs;
    for (; next_imu <= end + kImuPeriodNs; next_imu += kImuPeriodNs) {
      sensors->pushImu(stationaryImu(next_imu));
    }
  }
  /// False if the loop has not taken every frame within 10 s.
  [[nodiscard]] bool waitForTaken() {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (subscription->size() != 0) {
      if (std::chrono::steady_clock::now() > deadline) {
        return false;
      }
      std::this_thread::sleep_for(1ms);
    }
    return true;
  }

  Fixture f{cameraConfig()};
  msensor::Topic<msensor::CameraFrame> camera;
  std::shared_ptr<msensor::Subscription<msensor::CameraFrame>> subscription;
  std::shared_ptr<FakeSensors> sensors;
  std::unique_ptr<mslam::SlamRunner> runner;
  std::atomic<bool> stop{false};
  std::uint64_t next_imu = kScanBaseNs;
  std::thread thread;
};

constexpr int kCameraScans = 30;

TEST(SlamRunnerImages, AreThoseOfTheSynchronousReplay) {
  Fixture replay{cameraConfig()};
  std::uint64_t next_imu = kScanBaseNs;
  for (int i = 0; i < kCameraScans; ++i) {
    const auto scan = timedRoomScan(i);
    for (; next_imu <= scan.header.timestamp + kScanPeriodNs + kImuPeriodNs;
         next_imu += kImuPeriodNs) {
      replay.pipeline.pushImu(stationaryImu(next_imu));
    }
    replay.pipeline.pushFrame(frameInScan(i));
    replay.pipeline.processSyncedScan(scan);
  }
  replay.pipeline.finish();

  CameraLoop live;
  for (int i = 0; i < kCameraScans; ++i) {
    live.publish(i);
    live.pushImuThrough(i);
    live.sensors->pushScan(timedRoomScan(i));
    ASSERT_TRUE(live.f.output.waitFor(
        [i](const RecordingOutput &o) { return o.scans_ == i + 1; }));
  }
  live.join();
  live.f.pipeline.finish();

  const auto expected = replay.pipeline.runGraph();
  const auto graph = live.f.pipeline.runGraph();
  ASSERT_GE(expected.keyframes.size(), 3U);
  ASSERT_EQ(graph.keyframes.size(), expected.keyframes.size());
  expectImagesOfTheOpeningScans(expected);
  expectImagesOfTheOpeningScans(graph);
  for (std::size_t k = 0; k < graph.keyframes.size(); ++k) {
    EXPECT_EQ(graph.keyframes[k].image->jpeg,
              expected.keyframes[k].image->jpeg);
  }
}

// No Reset here: it would forget the frames by itself.
TEST(SlamRunnerImages, FramesTakenWhileStoppedNeverGetIn) {
  CameraLoop live;
  live.runner->stopProcessing();
  std::this_thread::sleep_for(30ms);
  // Stamps inside the scans that follow.
  for (int i = 0; i < 3; ++i) {
    live.publish(i);
  }
  ASSERT_TRUE(live.waitForTaken());
  live.runner->startProcessing();
  for (int i = 0; i < 3; ++i) {
    live.pushImuThrough(i);
    live.sensors->pushScan(timedRoomScan(i));
    ASSERT_TRUE(live.f.output.waitFor(
        [i](const RecordingOutput &o) { return o.scans_ == i + 1; }));
  }
  live.join();
  EXPECT_EQ(live.f.pipeline.keyframeImages().counts().frames, 0U);
}

TEST(SlamRunnerImages, ASaveHasTheFramesThatArrivedBeforeIt) {
  CameraLoop *loop = nullptr;
  std::atomic<bool> published{false};
  std::atomic<std::size_t> seen{0};
  CameraLoop live(
      [&](std::size_t) {
        loop->publish(0);
        published = true;
      },
      [&](const mslam::SlamPipeline &pipeline) {
        if (published.exchange(false)) {
          seen = pipeline.keyframeImages().counts().frames;
        }
        return true;
      });
  loop = &live;
  live.pushImuThrough(0);
  live.sensors->pushScan(timedRoomScan(0));
  ASSERT_TRUE(live.f.output.waitFor(
      [](const RecordingOutput &o) { return o.scans_ == 1; }));
  EXPECT_EQ(seen, 1U);
}

TEST(SlamRunnerImages, FramesQueuedAtTheEndAreTaken) {
  CameraLoop *loop = nullptr;
  std::atomic<bool> last{false};
  // Published at the scan's save point, after the loop's last take before the
  // scan, and the loop ends after it.
  CameraLoop live([&last](std::size_t) { last = true; },
                  [&](const mslam::SlamPipeline &) {
                    if (last.exchange(false)) {
                      loop->publish(0);
                      loop->stop.store(true);
                    }
                    return true;
                  });
  loop = &live;
  live.pushImuThrough(0);
  live.sensors->pushScan(timedRoomScan(0));
  live.thread.join();
  EXPECT_EQ(live.f.pipeline.keyframeImages().counts().frames, 1U);
  EXPECT_EQ(live.f.pipeline.keyframeImages().counts().inside, 1U);
}

} // namespace
