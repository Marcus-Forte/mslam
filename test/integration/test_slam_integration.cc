// End-to-end replay of a recording through the SLAM, three ways:
//
//  - synchronously through SlamPipeline, the way bench_slam does it (the
//    reference: no threads, no clock);
//  - through the live loop (SlamRunner + SensorInput) fed by the playback
//    driver on its own thread;
//  - and, with TBB, synchronously again with slam.num_threads = 4,
//    which must give the same pose as the first replay to the last bit.
//
// mslam.jsonc has no preprocessor.deskew_translation key, so the replays run
// the translation deskew, the default of a config file. A second suite,
// SlamIntegrationRotationOnlyDeskew, replays the same recording the same ways
// with the key off (its own config copy) to keep the rotation-only path
// covered, and compares the two.
//
// The live run is deterministic: the sensor input blocks the playback thread
// instead of dropping (SensorOverflow::Block), the playback is unpaced, the
// IMU wait is far longer than any scheduling stall, and the run starts and
// stops on events, not on sleeps. Nothing in it is decided by the wall clock,
// so it gives the same pose on every run and under any load, and that pose
// must equal the synchronous one bit for bit.

#include "msensor/conversions/lidar_imu_conversions.hh"
#include "msensor/recorder/recording_driver.hh"
#include "msensor/recorder/scan_player.hh"
#include "mslam/config/JsonConfig.hh"
#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/ImuScanSync.hh"
#include "mslam/slam/Preprocessor.hh"
#include "mslam/slam/ScanTrajectory.hh"
#include "mslam/slam/Slam.hh"
#include "mslam/slam/SlamOutput.hh"
#include "mslam/slam/SlamPipeline.hh"
#include "mslam/slam/SlamRunner.hh"
#include "mslam/slam/Transform.hh"
#include "mslam/utils/Parallel.hh"

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <deque>
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

using namespace std::chrono_literals;

// A loop-closure / drift check: the recording walks a closed loop, so the final
// position should be back near the origin. Only translation is asserted here.
// This is LiDAR-inertial odometry without loop closure, so heading is not
// expected to return to zero (the living_room_garden run ends ~0.49 rad off).
constexpr double k_max_origin_offset_m = 0.1;

// The live run takes no decision on the wall clock as long as the playback
// thread is never starved for this long. A scan whose IMU samples never arrive
// (a recording that ends on a scan) is processed after this wait.
constexpr auto k_max_imu_wait = 30s;
// Fails the test instead of hanging if the live run cannot finish.
constexpr auto k_watchdog = 180s;

/// Pose-graph strategy: where the corrected (map frame) trajectory ended.
struct PoseGraphOutcome {
  mslam::Pose3D map_pose;
  std::size_t keyframes = 0;
  std::size_t accepted_loops = 0;
  std::size_t rejected_loops = 0;
  /// Keyframe gap (`to - from`) of every loop edge in the final graph.
  std::vector<std::size_t> loop_gaps;
  /// Newest keyframe of the loop edges whose gap is at least
  /// `k_revisit_min_gap` (0 = none): where the revisit closed.
  std::size_t first_revisit_keyframe = 0;

  /// The exported trajectory (resolveTrajectory() of the pipeline's records
  /// against the final result).
  std::size_t trajectory_rows = 0;
  /// Largest difference between the opening scan's row of each keyframe and
  /// that keyframe's optimized pose (matrix entries).
  double max_opening_row_error = 0.0;
  std::size_t keyframes_without_opening_row = 0;
  /// The last row equals `mapFromOdom() * getTransform()` bit for bit.
  bool last_row_is_the_map_pose = false;
};

/// A loop edge spanning this many keyframes closes a real revisit, not a
/// neighbour (loop_min_separation is 10).
constexpr std::size_t k_revisit_min_gap = 100;

/// What one replay ended with.
struct ReplayResult {
  mslam::Pose3D pose; ///< odom frame (the estimator's own pose)
  std::optional<PoseGraphOutcome> graph; ///< only with the pose-graph strategy
  mslam::RegistrationStats registration;
  mslam::ImuSyncStats sync;
  std::size_t scans = 0; ///< scans the pipeline processed
  mslam::Preprocessor::Stats preprocess;
};

std::shared_ptr<mslam::VoxelHashMap>
makeMap(const mslam::SlamConfiguration &config) {
  auto map = std::make_shared<mslam::VoxelHashMap>(
      config.map_parameters.resolution,
      config.map_parameters.max_points_per_voxel);
  map->setNumAdjacentVoxelSearch(config.map_parameters.search_radius);
  return map;
}

ReplayResult resultOf(const mslam::Slam &slam,
                      const mslam::SlamPipeline &pipeline) {
  ReplayResult result{slam.getPose(),           std::nullopt,
                      slam.registrationStats(), pipeline.syncStats(),
                      pipeline.timings().scans, pipeline.preprocessStats()};
  if (const auto graph = pipeline.backendResult()) {
    const Eigen::Affine3d map = pipeline.mapFromOdom() * slam.getTransform();
    const Eigen::Matrix3d rotation = map.linear();
    const Eigen::Vector3d position = map.translation();
    const Eigen::Vector3d euler = mslam::rotationToEuler(rotation);
    PoseGraphOutcome outcome;
    outcome.map_pose << position.x(), position.y(), position.z(), euler.x(),
        euler.y(), euler.z();
    outcome.keyframes = graph->stats.keyframes;
    outcome.accepted_loops = graph->stats.candidates_accepted;
    outcome.rejected_loops = graph->stats.candidates_rejected;
    for (const auto &edge : graph->edges) {
      if (edge.kind != mslam::EdgeKind::Loop) {
        continue;
      }
      const std::size_t gap = edge.to - edge.from;
      outcome.loop_gaps.push_back(gap);
      if (gap >= k_revisit_min_gap &&
          (outcome.first_revisit_keyframe == 0 ||
           edge.to < outcome.first_revisit_keyframe)) {
        outcome.first_revisit_keyframe = edge.to;
      }
    }
    const auto rows =
        mslam::resolveTrajectory(pipeline.scanRecords(), graph.get());
    outcome.trajectory_rows = rows.size();
    outcome.last_row_is_the_map_pose =
        !rows.empty() && rows.back().pose.matrix() == map.matrix();
    std::vector<bool> opened(graph->poses.size(), false);
    const auto &records = pipeline.scanRecords();
    for (std::size_t i = 0; i < rows.size(); ++i) {
      const auto k = static_cast<std::size_t>(records[i].keyframe_id);
      if (k < opened.size() && !opened[k]) {
        opened[k] = true;
        outcome.max_opening_row_error =
            std::max(outcome.max_opening_row_error,
                     (rows[i].pose.matrix() - graph->poses[k].matrix())
                         .cwiseAbs()
                         .maxCoeff());
      }
    }
    outcome.keyframes_without_opening_row = static_cast<std::size_t>(
        std::count(opened.begin(), opened.end(), false));
    result.graph = outcome;
  }
  return result;
}

/// The reference: the recording read in file order on the calling thread.
/// Scans wait until the IMU stream has reached their end, as in bench_slam.
ReplayResult replaySynchronously(const mslam::SlamConfiguration &config,
                                 const std::shared_ptr<spdlog::logger> &logger,
                                 const std::filesystem::path &recording) {
  mslam::Slam slam(logger, config, makeMap(config));
  mslam::NullSlamOutput output;
  mslam::SlamPipeline pipeline(slam, config, logger, output);
  msensor::ScanPlayer player{recording};

  std::deque<mslam::Scan> pending;
  const auto drain = [&](bool flush) {
    while (!pending.empty() && (flush || pipeline.imuCovers(pending.front()))) {
      pipeline.processSyncedScan(pending.front());
      pending.pop_front();
    }
  };

  while (player.next()) {
    const auto &entry = player.getLastEntry();
    if (entry.entry_case() == sensors::RecordingEntry::kImu) {
      pipeline.pushImu(msensor::fromProtobuf(entry.imu()));
      drain(false);
    } else if (entry.entry_case() == sensors::RecordingEntry::kScan) {
      auto scan = msensor::fromProtobuf(entry.scan());
      if (scan.points.empty()) {
        continue;
      }
      pending.push_back(std::move(scan));
      drain(false);
    }
  }
  drain(true);
  pipeline.finish(); // pose graph: seal the last keyframe (no-op otherwise)
  return resultOf(slam, pipeline);
}

/// Counts the scans the pipeline finished: it publishes exactly one map
/// increment per processed scan.
class CountingOutput final : public mslam::ISlamOutput {
public:
  void updatePose(const mslam::Pose3D &) override {}
  void updateTransformedScan(mslam::PointCloud) override {}
  using mslam::ISlamOutput::updateMapIncrement;
  void updateMapIncrement(mslam::PointCloud) override {
    processed_scans_.fetch_add(1);
  }
  void reset() override {}

  std::size_t processedScans() const { return processed_scans_.load(); }

private:
  std::atomic<std::size_t> processed_scans_{0};
};

/// The playback driver as the loop's sensors. It starts the playback when the
/// loop has registered its callbacks (so no sample is emitted into the void and
/// no sleep is needed), and counts the scans it hands over.
class ReplaySource final : public msensor::ILidar, public msensor::IImu {
public:
  ReplaySource(std::shared_ptr<msensor::RecordingSensorDriver> driver,
               bool with_lidar, bool with_imu)
      : driver_(std::move(driver)), needs_lidar_(with_lidar),
        needs_imu_(with_imu) {}

  void init() override { driver_->init(); }
  void startSampling() override {} // started by the registrations
  void stopSampling() override { driver_->stopSampling(); }

  void setScanCallback(ScanCallback callback) override {
    if (!callback) {
      driver_->setScanCallback({});
      return;
    }
    driver_->setScanCallback(
        [this, callback = std::move(callback)](msensor::Scan3DI scan) {
          if (!scan.points.empty()) {
            emitted_scans_.fetch_add(1); // the loop skips empty scans
          }
          callback(std::move(scan));
        });
    has_lidar_ = true;
    startWhenRegistered();
  }

  void setImuCallback(ImuCallback callback) override {
    const bool registering = static_cast<bool>(callback);
    driver_->setImuCallback(std::move(callback));
    if (registering) {
      has_imu_ = true;
      startWhenRegistered();
    }
  }

  /// True once the whole recording was handed over.
  bool finished() const { return driver_->isFinished(); }
  std::size_t emittedScans() const { return emitted_scans_.load(); }

private:
  // Both registrations come from the loop thread, one after the other.
  void startWhenRegistered() {
    if (started_ || (needs_lidar_ && !has_lidar_) ||
        (needs_imu_ && !has_imu_)) {
      return;
    }
    started_ = true;
    driver_->startSampling();
  }

  std::shared_ptr<msensor::RecordingSensorDriver> driver_;
  bool needs_lidar_;
  bool needs_imu_;
  bool has_lidar_ = false;
  bool has_imu_ = false;
  bool started_ = false;
  std::atomic<std::size_t> emitted_scans_{0};
};

/// A live run and what it observed besides the result.
struct LiveRun {
  ReplayResult result;
  std::size_t emitted_scans = 0;
  std::size_t dropped_scans = 0;
  std::size_t imu_wait_timeouts = 0;
  bool finished = false; ///< false: the watchdog ended the run
};

LiveRun replayThroughTheLiveLoop(const mslam::SlamConfiguration &config,
                                 const std::shared_ptr<spdlog::logger> &logger,
                                 const std::filesystem::path &recording) {
  // Speed 0: unpaced. The blocking sensor input holds the playback thread
  // back, so the replay runs exactly as fast as the SLAM takes the data.
  auto driver =
      std::make_shared<msensor::RecordingSensorDriver>(recording, 0.0);
  auto source = std::make_shared<ReplaySource>(driver, config.with_lidar,
                                               config.with_imu);
  source->init();

  mslam::Slam slam(logger, config, makeMap(config));
  CountingOutput output;
  mslam::SlamPipeline pipeline(slam, config, logger, output);

  mslam::SlamRunnerOptions options;
  options.max_imu_wait = k_max_imu_wait;
  options.input.overflow = mslam::SensorOverflow::Block;
  mslam::SlamRunner runner(pipeline, source, source, config, logger, options);

  // The live loop stays alive when the sensors go quiet, so end the run when
  // every scan the playback handed over has been processed.
  std::atomic<bool> stop_requested{false};
  std::atomic<bool> finished{false};
  std::thread watcher([&] {
    const auto deadline = std::chrono::steady_clock::now() + k_watchdog;
    while (std::chrono::steady_clock::now() < deadline) {
      if (source->finished() &&
          output.processedScans() == source->emittedScans()) {
        finished.store(true);
        break;
      }
      std::this_thread::sleep_for(1ms);
    }
    stop_requested.store(true);
  });

  runner.run(stop_requested);
  watcher.join();
  source->stopSampling();

  LiveRun run;
  run.result = resultOf(slam, pipeline);
  run.emitted_scans = source->emittedScans();
  run.dropped_scans = runner.droppedScans();
  run.imu_wait_timeouts = runner.imuWaitTimeouts();
  run.finished = finished.load();
  return run;
}

double positionNorm(const mslam::Pose3D &pose) {
  return std::sqrt(pose[0] * pose[0] + pose[1] * pose[1] + pose[2] * pose[2]);
}

std::ostream &operator<<(std::ostream &os, const ReplayResult &r) {
  const auto precision = os.precision(9);
  os << std::fixed << "pose=[" << r.pose[0] << " " << r.pose[1] << " "
     << r.pose[2] << " " << r.pose[3] << " " << r.pose[4] << " " << r.pose[5]
     << "] scans=" << r.scans << " imu_path=" << r.registration.imu_scans
     << " lidar_only=" << r.registration.lidar_only_scans
     << " uncovered=" << r.sync.scans_uncovered << " splits=" << r.sync.splits;
  os.unsetf(std::ios::fixed);
  os.precision(precision);
  return os;
}

class SlamIntegration : public ::testing::Test {
protected:
  // Both replays run once for the whole suite.
  static void SetUpTestSuite() {
    const std::filesystem::path source_dir{MSLAM_SOURCE_DIR};
    const auto recording = source_dir / "test/data/living_room_garden.pbscan";
    if (!std::filesystem::exists(recording)) {
      return; // every test skips
    }

    // Test-scoped config, deliberately independent of config/mslam.jsonc.
    mslam::JsonConfig json_config(source_dir / "test/integration/mslam.jsonc");
    json_config.load();
    const auto config = json_config.getConfig();

    auto logger = spdlog::default_logger();
    logger->set_level(spdlog::level::off);

    synchronous_ = replaySynchronously(config, logger, recording);
    // The same recording with the pose-graph back end (synchronous: no
    // thread, so the result does not depend on timing).
    mslam::JsonConfig graph_json(source_dir /
                                 "test/integration/mslam_pose_graph.jsonc");
    graph_json.load();
    pose_graph_ =
        replaySynchronously(graph_json.getConfig(), logger, recording);
    live_ = replayThroughTheLiveLoop(config, logger, recording);
    if (mslam::ParallelExecutor::available()) {
      auto parallel_config = config;
      parallel_config.parameters.num_threads = 4;
      four_threads_ = replaySynchronously(parallel_config, logger, recording);
    }

    std::cout << "Synchronous: " << *synchronous_ << "\n"
              << "Live loop:   " << live_->result
              << " dropped_scans=" << live_->dropped_scans
              << " imu_wait_timeouts=" << live_->imu_wait_timeouts << "\n";
    std::cout << "Pose graph:  " << *pose_graph_;
    if (const auto &g = pose_graph_->graph) {
      std::cout << " map_pose=[" << g->map_pose[0] << " " << g->map_pose[1]
                << " " << g->map_pose[2] << " " << g->map_pose[3] << " "
                << g->map_pose[4] << " " << g->map_pose[5]
                << "] keyframes=" << g->keyframes
                << " loops accepted=" << g->accepted_loops
                << " rejected=" << g->rejected_loops;
    }
    std::cout << "\n";
    if (four_threads_.has_value()) {
      std::cout << "4 threads:   " << *four_threads_ << "\n";
    }
  }

  static void TearDownTestSuite() {
    synchronous_.reset();
    live_.reset();
    four_threads_.reset();
    pose_graph_.reset();
  }

  void SetUp() override {
    if (!live_.has_value()) {
      GTEST_SKIP() << "Missing recording test/data/living_room_garden.pbscan "
                      "(untracked sample data)";
    }
  }

  static std::optional<ReplayResult> synchronous_;
  static std::optional<LiveRun> live_;
  /// The synchronous replay with slam.num_threads = 4 (absent without TBB).
  static std::optional<ReplayResult> four_threads_;
  /// The synchronous replay with strategy = pose_graph.
  static std::optional<ReplayResult> pose_graph_;
};

std::optional<ReplayResult> SlamIntegration::synchronous_;
std::optional<LiveRun> SlamIntegration::live_;
std::optional<ReplayResult> SlamIntegration::four_threads_;
std::optional<ReplayResult> SlamIntegration::pose_graph_;

TEST_F(SlamIntegration, LivingRoomGardenReturnsToOrigin) {
  ASSERT_TRUE(live_->finished) << "The live run did not consume the recording";

  const auto &pose = live_->result.pose;
  const double position_error_m = positionNorm(pose);
  const double rotation_error_rad =
      std::sqrt(pose[3] * pose[3] + pose[4] * pose[4] + pose[5] * pose[5]);
  RecordProperty("final_position_error_m", std::to_string(position_error_m));
  RecordProperty("final_rotation_error_rad",
                 std::to_string(rotation_error_rad));

  EXPECT_LT(position_error_m, k_max_origin_offset_m)
      << "Final position error is " << position_error_m << " m (pos=["
      << pose[0] << ", " << pose[1] << ", " << pose[2] << "])";
  EXPECT_LT(positionNorm(synchronous_->pose), k_max_origin_offset_m);
}

// The live loop over a lossless source must lose nothing and take no timing
// decision.
TEST_F(SlamIntegration, LiveLoopLosesNothing) {
  ASSERT_TRUE(live_->finished) << "The live run did not consume the recording";

  EXPECT_EQ(live_->dropped_scans, 0U);
  EXPECT_EQ(live_->imu_wait_timeouts, 0U);
  EXPECT_EQ(live_->result.scans, live_->emitted_scans);
  EXPECT_EQ(live_->result.sync.stale_dropped, 0U);
  EXPECT_EQ(live_->result.sync.overflow_dropped, 0U);
}

// ... and then it is the same computation as the synchronous replay: the same
// scans with the same IMU windows in the same order, so the same pose to the
// last bit. This is what makes the run above repeatable.
TEST_F(SlamIntegration, LiveLoopMatchesTheSynchronousReplay) {
  ASSERT_TRUE(live_->finished) << "The live run did not consume the recording";
  const auto &live = live_->result;
  const auto &sync = *synchronous_;

  EXPECT_EQ(live.scans, sync.scans);
  EXPECT_EQ(live.registration.imu_scans, sync.registration.imu_scans);
  EXPECT_EQ(live.registration.lidar_only_scans,
            sync.registration.lidar_only_scans);
  EXPECT_EQ(live.sync.scans, sync.sync.scans);
  EXPECT_EQ(live.sync.scans_uncovered, sync.sync.scans_uncovered);
  EXPECT_EQ(live.sync.splits, sync.sync.splits);

  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(live.pose[i], sync.pose[i])
        << "pose[" << i << "] differs by " << live.pose[i] - sync.pose[i];
  }
}

// The parallel correspondence search and normal estimation write each result
// into its own slot and keep every order-dependent step sequential, so the
// thread count cannot change the result. A difference here is a bug in that
// code, not floating-point noise.
TEST_F(SlamIntegration, FourThreadsMatchTheSynchronousReplay) {
  if (!four_threads_.has_value()) {
    GTEST_SKIP() << "built without TBB";
  }
  const auto &parallel = *four_threads_;
  const auto &sync = *synchronous_;

  EXPECT_EQ(parallel.scans, sync.scans);
  EXPECT_EQ(parallel.registration.imu_scans, sync.registration.imu_scans);
  EXPECT_EQ(parallel.registration.lidar_only_scans,
            sync.registration.lidar_only_scans);
  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(parallel.pose[i], sync.pose[i])
        << "pose[" << i << "] differs by " << parallel.pose[i] - sync.pose[i];
  }
}

// The default config translates: every scan with a velocity estimate goes
// through the translation deskew (preprocessor.deskew_translation is on when
// the key is absent and deskew, imu and points_per_second allow it).
TEST_F(SlamIntegration, TheDefaultConfigTranslatesEveryScanWithAnEstimate) {
  const auto &sync = *synchronous_;
  const auto &stats = sync.preprocess;
  const std::size_t registered =
      sync.scans - static_cast<std::size_t>(mslam::SlamPipeline::kInitScans);

  EXPECT_EQ(sync.registration.lidar_only_scans, 0U);
  EXPECT_EQ(sync.sync.scans_uncovered, 0U);
  EXPECT_EQ(stats.scans_deskew_without_imu, 0U);
  EXPECT_EQ(stats.velocity_clamps, 0U);
  // All but the first scan after the seed scans, whose velocity is not an
  // estimate yet.
  EXPECT_EQ(stats.scans_rotation_only, 1U);
  EXPECT_EQ(stats.scans_translated, registered - 1);
  EXPECT_GT(stats.points_deskewed, 0U);
  EXPECT_EQ(stats.points_deskewed, stats.points_selected);
}

// The pose-graph strategy leaves the odometry alone and corrects it on the
// output side. The recording does not end exactly where it started (the
// odometry ends 0.0446 m from the origin and nobody knows the true end), so the
// corrected pose is not expected to go to the origin: it must stay close to the
// odometry pose, and a jump bigger than the threshold means a bad loop edge.
// Measured 2026-12-08 (dev container, aarch64, GCC 16, translation deskew, the
// default): the map pose ends 0.9 mm from the odom pose and 0.0444 m from the
// origin, with 31 accepted and 0 rejected loop verifications; the threshold
// leaves a factor of about 20.
constexpr double k_max_map_odom_offset_m = 0.02;

TEST_F(SlamIntegration, PoseGraphClosesTheLoop) {
  ASSERT_TRUE(pose_graph_->graph.has_value());
  const auto &graph = *pose_graph_->graph;
  const auto &sync = *synchronous_;
  RecordProperty("pose_graph_loops_accepted",
                 std::to_string(graph.accepted_loops));

  EXPECT_GE(graph.accepted_loops, 1U);
  EXPECT_GT(graph.keyframes, 10U);

  // The odom frame is the odometry's, bit for bit.
  EXPECT_EQ(pose_graph_->scans, sync.scans);
  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(pose_graph_->pose[i], sync.pose[i])
        << "odom pose[" << i << "] differs by "
        << pose_graph_->pose[i] - sync.pose[i];
  }

  // The map frame stays near it and inside the origin gate.
  const Eigen::Vector3d odom_position(sync.pose[0], sync.pose[1], sync.pose[2]);
  const Eigen::Vector3d map_position(graph.map_pose[0], graph.map_pose[1],
                                     graph.map_pose[2]);
  EXPECT_LT((map_position - odom_position).norm(), k_max_map_odom_offset_m);
  EXPECT_LT(positionNorm(graph.map_pose), k_max_origin_offset_m);
}

// The same recording with preprocessor.deskew_translation off
// (test/integration/mslam_rotation_only_deskew.jsonc: mslam.jsonc plus that
// key), the deskew the SLAM had before the translation became the default. It
// keeps that path covered: the pose is near the origin and the live loop and
// the 4-thread replay are the synchronous replay bit for bit, no scan is
// translated, and the default config (mslam.jsonc, translation) predicts the
// registered pose better than this one.
//
// Measured 2026-12-07 (dev container, aarch64, GCC 16, bench_slam, same
// config): pose [0.043684327 -0.000851051 0.001199693 -0.003658588
// 0.002039034 0.487323628], first-round correction 8.998 mm (the default:
// pose [0.044527819 -0.000733203 0.001518596 -0.003633488 0.002219126
// 0.487132320], 4.466 mm).
class SlamIntegrationRotationOnlyDeskew : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    const std::filesystem::path source_dir{MSLAM_SOURCE_DIR};
    const auto recording = source_dir / "test/data/living_room_garden.pbscan";
    if (!std::filesystem::exists(recording)) {
      return; // every test skips
    }
    mslam::JsonConfig json_config(
        source_dir / "test/integration/mslam_rotation_only_deskew.jsonc");
    json_config.load();
    const auto config = json_config.getConfig();
    ASSERT_FALSE(config.preprocessor.deskew_translation);

    auto logger = spdlog::default_logger();
    logger->set_level(spdlog::level::off);

    synchronous_ = replaySynchronously(config, logger, recording);
    live_ = replayThroughTheLiveLoop(config, logger, recording);
    if (mslam::ParallelExecutor::available()) {
      auto parallel_config = config;
      parallel_config.parameters.num_threads = 4;
      four_threads_ = replaySynchronously(parallel_config, logger, recording);
    }
    // The default config (translation deskew), for the comparison.
    mslam::JsonConfig default_json(source_dir / "test/integration/mslam.jsonc");
    default_json.load();
    const auto default_config = default_json.getConfig();
    ASSERT_TRUE(default_config.preprocessor.deskew_translation);
    translated_ = replaySynchronously(default_config, logger, recording);

    std::cout << "Rotation only, synchronous: " << *synchronous_ << "\n"
              << "Rotation only, live loop:   " << live_->result
              << " dropped_scans=" << live_->dropped_scans
              << " imu_wait_timeouts=" << live_->imu_wait_timeouts << "\n"
              << "Default (translation):      " << *translated_ << "\n";
  }

  static void TearDownTestSuite() {
    synchronous_.reset();
    live_.reset();
    four_threads_.reset();
    translated_.reset();
  }

  void SetUp() override {
    if (!live_.has_value()) {
      GTEST_SKIP() << "Missing recording test/data/living_room_garden.pbscan "
                      "(untracked sample data)";
    }
  }

  static std::optional<ReplayResult> synchronous_;
  static std::optional<LiveRun> live_;
  static std::optional<ReplayResult> four_threads_;
  /// The synchronous replay of the default config (translation deskew).
  static std::optional<ReplayResult> translated_;
};

std::optional<ReplayResult> SlamIntegrationRotationOnlyDeskew::synchronous_;
std::optional<LiveRun> SlamIntegrationRotationOnlyDeskew::live_;
std::optional<ReplayResult> SlamIntegrationRotationOnlyDeskew::four_threads_;
std::optional<ReplayResult> SlamIntegrationRotationOnlyDeskew::translated_;

TEST_F(SlamIntegrationRotationOnlyDeskew, ReturnsToTheOrigin) {
  ASSERT_TRUE(live_->finished) << "The live run did not consume the recording";
  RecordProperty("final_position_error_m",
                 std::to_string(positionNorm(live_->result.pose)));
  EXPECT_LT(positionNorm(live_->result.pose), k_max_origin_offset_m);
  EXPECT_LT(positionNorm(synchronous_->pose), k_max_origin_offset_m);
}

TEST_F(SlamIntegrationRotationOnlyDeskew, TranslatesNoScan) {
  const auto &stats = synchronous_->preprocess;
  EXPECT_EQ(stats.scans_translated, 0U);
  EXPECT_EQ(stats.velocity_clamps, 0U);
  EXPECT_EQ(synchronous_->registration.lidar_only_scans, 0U);
  EXPECT_EQ(live_->result.preprocess.scans_translated, 0U);
}

// The pose is not the rotation-only one, and the translation deskew's
// prediction fits the scans better: the registration has less left to correct
// in its first round.
TEST_F(SlamIntegrationRotationOnlyDeskew,
       ThePredictionMissesTheRegisteredPoseLess) {
  const auto &translated = translated_->registration;
  const auto &rotation_only = synchronous_->registration;
  ASSERT_GT(translated.first_round_scans, 1000U);

  EXPECT_NE(translated_->pose[0], synchronous_->pose[0]);
  EXPECT_LT(translated.meanFirstRoundTranslationMm(),
            0.8 * rotation_only.meanFirstRoundTranslationMm());
  EXPECT_LE(translated.meanFinalRmsMm(), rotation_only.meanFinalRmsMm());
}

TEST_F(SlamIntegrationRotationOnlyDeskew, LiveLoopLosesNothing) {
  ASSERT_TRUE(live_->finished) << "The live run did not consume the recording";
  EXPECT_EQ(live_->dropped_scans, 0U);
  EXPECT_EQ(live_->imu_wait_timeouts, 0U);
  EXPECT_EQ(live_->result.scans, live_->emitted_scans);
}

// The live loop is the same computation as the synchronous replay: the same
// scans with the same IMU windows, so the same velocity and bias at each scan
// end and the same pose to the last bit.
TEST_F(SlamIntegrationRotationOnlyDeskew, LiveLoopMatchesTheSynchronousReplay) {
  ASSERT_TRUE(live_->finished) << "The live run did not consume the recording";
  const auto &live = live_->result;
  const auto &sync = *synchronous_;

  EXPECT_EQ(live.scans, sync.scans);
  EXPECT_EQ(live.registration.imu_scans, sync.registration.imu_scans);
  EXPECT_EQ(live.registration.lidar_only_scans,
            sync.registration.lidar_only_scans);
  EXPECT_EQ(live.preprocess.scans_translated, sync.preprocess.scans_translated);
  EXPECT_EQ(live.preprocess.scans_rotation_only,
            sync.preprocess.scans_rotation_only);
  EXPECT_EQ(live.preprocess.points_selected, sync.preprocess.points_selected);
  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(live.pose[i], sync.pose[i])
        << "pose[" << i << "] differs by " << live.pose[i] - sync.pose[i];
  }
}

TEST_F(SlamIntegrationRotationOnlyDeskew,
       FourThreadsMatchTheSynchronousReplay) {
  if (!four_threads_.has_value()) {
    GTEST_SKIP() << "built without TBB";
  }
  const auto &parallel = *four_threads_;
  const auto &sync = *synchronous_;
  EXPECT_EQ(parallel.scans, sync.scans);
  EXPECT_EQ(parallel.preprocess.scans_translated,
            sync.preprocess.scans_translated);
  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(parallel.pose[i], sync.pose[i])
        << "pose[" << i << "] differs by " << parallel.pose[i] - sync.pose[i];
  }
}

// neighboorhood.pbscan: a 214 m outdoor walk (5954 scans, 286 s) that comes
// back past its start at about 183 s and then stands still about 1 m from it
// for the last 90 s. The odometry drifts, the loop closer verifies the return
// to the start, and the optimization pulls the map frame back. Its own suite
// and CTest entry, since one replay takes about 40 s.
//
// The reference is the map pose of this synchronous replay (dev container,
// aarch64, GCC 16, 2026-12-08, the default config of a file: translation
// deskew, loop_max_rms 0.05; bench_slam gives the same): odom [-0.737045071
// 0.696935434 -0.896609998 0.074298688 0.138573725 1.289207348], map
// [-0.280246542 0.839715010 -0.148251595 0.073334800 0.140536577 1.265739075],
// 411 keyframes, 45 of 48 loop verifications accepted (3 rejected) with gaps
// 344 / 385 / 410 keyframes (min / median / max), the first revisit at
// keyframe 366, a map-odom correction of 0.888 m. The rotation-only deskew,
// with the gate at 0.08 (it rejected every verification at 0.05), gave map
// [-0.285243254 0.836434214 -0.153361548 0.064470101 0.144025910 1.268837232]
// (410 keyframes, 48 of 48, gaps 341 to 409, correction 0.90 m): 7.9 mm and
// 0.009 rad from this one. The true final pose is not measured (the owner
// placed the device about 1 m from the start); the owner's live run through
// playback_publisher, which may drop scans and so is not reproducible, ended
// near [-0.835 0.679 -0.656 0.071 0.148 1.259].
//
// What is gated: a revisit closes, late in the recording; it moves the map
// frame far from the odometry (0.888 m measured, so the 0.5 m threshold keeps
// its margin); and the map pose stays near the reference (another toolchain
// rounds differently, so not to the digit).
constexpr double k_neighborhood_min_correction_m = 0.5;
constexpr double k_neighborhood_max_position_error_m = 0.1;
constexpr double k_neighborhood_max_rotation_error_rad = 0.02;
const mslam::Pose3D k_neighborhood_reference_map_pose =
    (mslam::Pose3D() << -0.280246542, 0.839715010, -0.148251595, 0.073334800,
     0.140536577, 1.265739075)
        .finished();

class NeighborhoodLoopClosure : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    const std::filesystem::path source_dir{MSLAM_SOURCE_DIR};
    const auto recording = source_dir / "test/data/neighboorhood.pbscan";
    if (!std::filesystem::exists(recording)) {
      return; // every test skips
    }
    mslam::JsonConfig json_config(source_dir /
                                  "test/integration/mslam_neighborhood.jsonc");
    json_config.load();

    auto logger = spdlog::default_logger();
    logger->set_level(spdlog::level::off);
    replay_ = replaySynchronously(json_config.getConfig(), logger, recording);

    std::cout << "Neighborhood: " << *replay_;
    if (const auto &g = replay_->graph) {
      std::cout << " map_pose=[" << g->map_pose[0] << " " << g->map_pose[1]
                << " " << g->map_pose[2] << " " << g->map_pose[3] << " "
                << g->map_pose[4] << " " << g->map_pose[5]
                << "] keyframes=" << g->keyframes
                << " loops accepted=" << g->accepted_loops
                << " rejected=" << g->rejected_loops
                << " first_revisit_keyframe=" << g->first_revisit_keyframe;
    }
    std::cout << "\n";
  }

  static void TearDownTestSuite() { replay_.reset(); }

  void SetUp() override {
    if (!replay_.has_value()) {
      GTEST_SKIP() << "Missing recording test/data/neighboorhood.pbscan "
                      "(untracked sample data)";
    }
  }

  static std::optional<ReplayResult> replay_;
};

std::optional<ReplayResult> NeighborhoodLoopClosure::replay_;

TEST_F(NeighborhoodLoopClosure, ReplayIsComplete) {
  EXPECT_EQ(replay_->scans, 5954U);
  EXPECT_EQ(replay_->sync.scans_uncovered, 0U);
  EXPECT_EQ(replay_->registration.lidar_only_scans, 0U);
}

TEST_F(NeighborhoodLoopClosure, ClosesTheLoopNearTheEnd) {
  ASSERT_TRUE(replay_->graph.has_value());
  const auto &graph = *replay_->graph;
  std::size_t revisits = 0;
  for (const std::size_t gap : graph.loop_gaps) {
    revisits += gap >= k_revisit_min_gap ? 1U : 0U;
  }
  RecordProperty("revisit_loops", std::to_string(revisits));

  ASSERT_GE(revisits, 1U) << "no loop edge spans " << k_revisit_min_gap
                          << " keyframes: the return to the start never closed";
  // The return to the start comes in the last fifth of the keyframes.
  EXPECT_GT(graph.first_revisit_keyframe, graph.keyframes * 4 / 5)
      << "first revisit at keyframe " << graph.first_revisit_keyframe << " of "
      << graph.keyframes;
}

// The exported trajectory: one row per scan, each keyframe's first scan on the
// keyframe's optimized pose, and the last row the pose bench_slam prints.
TEST_F(NeighborhoodLoopClosure, TheExportedTrajectoryMatchesTheGraph) {
  ASSERT_TRUE(replay_->graph.has_value());
  const auto &graph = *replay_->graph;
  EXPECT_EQ(graph.trajectory_rows, replay_->scans);
  EXPECT_EQ(graph.keyframes_without_opening_row, 0U);
  EXPECT_LT(graph.max_opening_row_error, 1e-9);
  EXPECT_TRUE(graph.last_row_is_the_map_pose);
}

TEST_F(NeighborhoodLoopClosure, CorrectionMovesTheMapPoseToTheReference) {
  ASSERT_TRUE(replay_->graph.has_value());
  const auto &map_pose = replay_->graph->map_pose;
  const auto &odom_pose = replay_->pose;

  // Pose3D is a row vector.
  const Eigen::Vector3d odom_position = odom_pose.head<3>().transpose();
  const Eigen::Vector3d map_position = map_pose.head<3>().transpose();
  const Eigen::Vector3d reference_position =
      k_neighborhood_reference_map_pose.head<3>().transpose();
  const double correction_m = (map_position - odom_position).norm();
  const double position_error_m = (map_position - reference_position).norm();
  const double rotation_error_rad =
      (map_pose.tail<3>() - k_neighborhood_reference_map_pose.tail<3>())
          .cwiseAbs()
          .maxCoeff();
  RecordProperty("map_odom_correction_m", std::to_string(correction_m));
  RecordProperty("map_reference_error_m", std::to_string(position_error_m));

  EXPECT_GT(correction_m, k_neighborhood_min_correction_m);
  EXPECT_LT(position_error_m, k_neighborhood_max_position_error_m);
  EXPECT_LT(rotation_error_rad, k_neighborhood_max_rotation_error_rad);
}

} // namespace
