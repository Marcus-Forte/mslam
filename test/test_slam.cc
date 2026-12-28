#include "mslam/slam/Slam.hh"

#include "SyntheticScene.hh"

#include "mslam/map/VoxelHashMap.hh"
#include "mslam/slam/ImuMath.hh"
#include "mslam/slam/Transform.hh"

#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>

#include <sstream>

#include <gtest/gtest.h>

namespace {

constexpr double k_gravity_mps2 = 9.80665;

std::shared_ptr<spdlog::logger> makeSilentLogger() {
  auto spdlog_logger = spdlog::default_logger();
  spdlog_logger->set_level(spdlog::level::off);
  return spdlog_logger;
}

class StaticMap final : public mslam::IMap {
public:
  mslam::PointCloud addScan(const mslam::PointCloud &scan) override {
    return scan;
  }

  ClosestNeighbor getClosestNeighbor(const mslam::Point &query) const override {
    return {query, 0.0F, 0, Eigen::Vector3f::Zero()};
  }

  std::size_t findClosestNeighbors(const mslam::Point & /*query*/,
                                   std::span<Neighbor> /*out*/) const override {
    return 0;
  }

  const mslam::PointCloud &getPointCloudRepresentation() const override {
    return points_;
  }

  void clear() override { points_.clear(); }

private:
  mslam::PointCloud points_;
};

TEST(Slam, PredictIntegratesAllAngularAxes) {
  auto logger = makeSilentLogger();
  auto map = std::make_shared<StaticMap>();
  mslam::Slam slam(logger, mslam::SlamConfiguration{}, map);

  msensor::IMUData imu{};
  imu.header.timestamp = 1'000'000'000ULL;
  slam.Predict(imu);

  imu.gx = 1.5F;
  imu.gy = -0.5F;
  imu.gz = 0.25F;
  imu.header.timestamp = 2'000'000'000ULL;
  slam.Predict(imu);

  const auto pose = slam.getPose();
  EXPECT_DOUBLE_EQ(pose[3], 1.5);
  EXPECT_DOUBLE_EQ(pose[4], -0.5);
  EXPECT_DOUBLE_EQ(pose[5], 0.25);
}

TEST(Slam, PredictIntegratesRotationOnSo3) {
  auto logger = makeSilentLogger();
  auto map = std::make_shared<StaticMap>();
  mslam::Slam slam(logger, mslam::SlamConfiguration{}, map);

  // First sample aligns gravity (level attitude) and seeds the integrator.
  msensor::IMUData imu{};
  imu.header.timestamp = 1'000'000'000ULL;
  imu.az = k_gravity_mps2;
  slam.Predict(imu);

  // Rotate about the non-principal axis (1, 0, 1) for one second.
  imu.gx = 1.0F;
  imu.gz = 1.0F;
  imu.header.timestamp = 2'000'000'000ULL;
  slam.Predict(imu);

  const Eigen::Vector3d omega(1.0, 0.0, 1.0);
  const Eigen::Matrix3d expected =
      Eigen::AngleAxisd(omega.norm(), omega.normalized()).toRotationMatrix();

  const auto pose = slam.getPose();
  const Eigen::Matrix3d actual =
      mslam::toAffine(0.0, 0.0, 0.0, pose[3], pose[4], pose[5]).linear();
  EXPECT_NEAR((actual - expected).norm(), 0.0, 1e-9);
}

TEST(Slam, PredictPreintegratesLinearAcceleration) {
  auto logger = makeSilentLogger();
  auto map = std::make_shared<StaticMap>();
  mslam::Slam slam(logger, mslam::SlamConfiguration{}, map);

  msensor::IMUData imu{};
  imu.header.timestamp = 1'000'000'000ULL;
  imu.az = k_gravity_mps2;
  slam.Predict(imu);

  imu.ax = 1.0F;
  imu.ay = -2.0F;
  imu.az = k_gravity_mps2;
  imu.header.timestamp = 2'000'000'000ULL;
  slam.Predict(imu);

  const auto pose = slam.getPose();
  EXPECT_NEAR(pose[0], 0.5, 1e-6);
  EXPECT_NEAR(pose[1], -1.0, 1e-6);
  EXPECT_NEAR(pose[2], 0.0, 1e-6);
}

TEST(Slam, PredictSeedsGravityAlignmentBeforeLinearAcceleration) {
  auto logger = makeSilentLogger();
  auto map = std::make_shared<StaticMap>();
  mslam::Slam slam(logger, mslam::SlamConfiguration{}, map);

  constexpr double k_roll = 0.35;
  constexpr double k_pitch = -0.25;
  const Eigen::Vector3d body_gravity =
      mslam::toAffine(0.0, 0.0, 0.0, k_roll, k_pitch, 0.0)
          .linear()
          .transpose() *
      Eigen::Vector3d(0.0, 0.0, k_gravity_mps2);

  msensor::IMUData imu{};
  imu.header.timestamp = 1'000'000'000ULL;
  imu.ax = static_cast<float>(body_gravity.x());
  imu.ay = static_cast<float>(body_gravity.y());
  imu.az = static_cast<float>(body_gravity.z());
  slam.Predict(imu);

  imu.header.timestamp = 2'000'000'000ULL;
  slam.Predict(imu);

  const auto pose = slam.getPose();
  EXPECT_NEAR(pose[0], 0.0, 1e-6);
  EXPECT_NEAR(pose[1], 0.0, 1e-6);
  EXPECT_NEAR(pose[2], 0.0, 1e-6);
  EXPECT_NEAR(pose[3], k_roll, 1e-6);
  EXPECT_NEAR(pose[4], k_pitch, 1e-6);
}

TEST(Slam, PredictUsesConfiguredGravityScaleForUnitGravityImu) {
  auto logger = makeSilentLogger();
  auto map = std::make_shared<StaticMap>();
  mslam::SlamConfiguration config;
  config.imu_acceleration_scale = k_gravity_mps2;
  mslam::Slam slam(logger, config, map);

  msensor::IMUData imu{};
  imu.header.timestamp = 1'000'000'000ULL;
  imu.az = 1.0F;
  slam.Predict(imu);

  imu.header.timestamp = 2'000'000'000ULL;
  slam.Predict(imu);

  const auto pose = slam.getPose();
  EXPECT_NEAR(pose[0], 0.0, 1e-6);
  EXPECT_NEAR(pose[1], 0.0, 1e-6);
  EXPECT_NEAR(pose[2], 0.0, 1e-6);
  EXPECT_NEAR(pose[3], 0.0, 1e-6);
  EXPECT_NEAR(pose[4], 0.0, 1e-6);
}

// A sample that goes back in time, or comes more than a second after the last
// one, integrates nothing: it drops the preintegration and the velocity and
// restarts the IMU clock, so the next sample integrates from it.
TEST(Slam, AnImuClockJumpRestartsTheIntegration) {
  constexpr std::uint64_t k_second = 1'000'000'000ULL;
  for (const std::uint64_t jump : {9 * k_second, 20 * k_second}) {
    SCOPED_TRACE(jump);
    auto map = std::make_shared<StaticMap>();
    mslam::Slam slam(makeSilentLogger(), mslam::SlamConfiguration{}, map);

    msensor::IMUData imu{};
    imu.az = k_gravity_mps2;
    imu.header.timestamp = 10 * k_second;
    slam.Predict(imu);
    imu.ax = 1.0F;
    imu.header.timestamp = 10 * k_second + k_second / 2;
    slam.Predict(imu);
    ASSERT_GT(slam.state().velocity.x(), 0.0);
    const double position = slam.state().position.x();

    imu.header.timestamp = jump;
    slam.Predict(imu);
    EXPECT_EQ(slam.state().velocity.x(), 0.0);
    EXPECT_EQ(slam.state().position.x(), position);
    EXPECT_EQ(slam.preintegrator().deltaTime(), 0.0);

    imu.header.timestamp = jump + k_second / 2;
    slam.Predict(imu);
    EXPECT_NEAR(slam.preintegrator().deltaTime(), 0.5, 1e-9);
    EXPECT_NEAR(slam.state().velocity.x(), 0.5, 1e-6);
  }
}

// LiDAR-only path (the default configuration, `with_imu = false`): the scan
// re-anchors the state on the map and the velocity estimate is dropped on
// purpose, so the IMU clock restarts too: the first sample after the scan only
// re-seeds it.
TEST(Slam, LidarOnlyUpdateResetsImuClockAtScanBoundary) {
  auto logger = makeSilentLogger();
  auto map = std::make_shared<StaticMap>();
  mslam::Slam slam(logger, mslam::SlamConfiguration{}, map);

  msensor::IMUData imu{};
  imu.header.timestamp = 1'000'000'000ULL;
  imu.az = k_gravity_mps2;
  slam.Predict(imu);

  imu.ax = 1.0F;
  imu.az = k_gravity_mps2;
  imu.header.timestamp = 2'000'000'000ULL;
  slam.Predict(imu);

  msensor::Scan3DI scan;
  slam.Update(scan);

  imu.header.timestamp = 3'000'000'000ULL;
  slam.Predict(imu);

  const auto pose_after_first_imu = slam.getPose();
  EXPECT_NEAR(pose_after_first_imu[0], 0.5, 1e-6);

  imu.header.timestamp = 4'000'000'000ULL;
  slam.Predict(imu);

  const auto pose_after_second_imu = slam.getPose();
  EXPECT_NEAR(pose_after_second_imu[0], 1.0, 1e-6);
}

// IMU path: only the preintegrator restarts at the scan. The IMU clock keeps
// running, so the interval between the last sample before a scan and the first
// one after it is integrated (it used to be lost: ~10% of the IMU time).
TEST(Slam, ImuUpdateKeepsTheImuClockAcrossTheScanBoundary) {
  auto logger = makeSilentLogger();
  auto map = std::make_shared<StaticMap>();
  mslam::SlamConfiguration config;
  config.with_imu = true;
  mslam::Slam slam(logger, config, map);

  msensor::IMUData imu{};
  imu.az = k_gravity_mps2;
  imu.ax = 1.0F;
  const auto feed = [&](std::uint64_t seconds) {
    imu.header.timestamp = seconds * 1'000'000'000ULL;
    slam.Predict(imu);
  };

  // Samples at 1 s .. 4 s, a scan after the 2 s and after the 4 s sample.
  feed(1);
  feed(2);
  slam.Update(msensor::Scan3DI{});
  EXPECT_NEAR(slam.registrationStats().preintegrated_seconds, 1.0, 1e-12);
  feed(3);
  feed(4);
  slam.Update(msensor::Scan3DI{});

  // The scans' preintegrators together cover the whole span of the samples,
  // including the 2 s -> 3 s interval across the first scan.
  const auto &stats = slam.registrationStats();
  EXPECT_EQ(stats.imu_scans, 2U);
  EXPECT_EQ(stats.lidar_only_scans, 0U);
  EXPECT_NEAR(stats.preintegrated_seconds, 3.0, 1e-12);
}

mslam::SlamConfiguration deadReckoningConfig() {
  mslam::SlamConfiguration config;
  config.with_imu = true; // scale 1: the samples are in m/s^2
  config.parameters.imu_fusion = mslam::ImuFusion::DeadReckoning;
  return config;
}

// Dead-reckoning fusion keeps the IMU clock across the scan like the
// preintegration path does: both restart only the preintegrator.
TEST(Slam, DeadReckoningUpdateKeepsTheImuClockAcrossTheScanBoundary) {
  auto logger = makeSilentLogger();
  auto map = std::make_shared<StaticMap>();
  mslam::Slam slam(logger, deadReckoningConfig(), map);

  msensor::IMUData imu{};
  imu.az = k_gravity_mps2;
  imu.ax = 1.0F;
  const auto feed = [&](std::uint64_t seconds) {
    imu.header.timestamp = seconds * 1'000'000'000ULL;
    slam.Predict(imu);
  };

  feed(1);
  feed(2);
  slam.Update(msensor::Scan3DI{});
  EXPECT_NEAR(slam.registrationStats().preintegrated_seconds, 1.0, 1e-12);
  feed(3);
  feed(4);
  slam.Update(msensor::Scan3DI{});

  const auto &stats = slam.registrationStats();
  EXPECT_EQ(stats.dead_reckoning_scans, 2U);
  EXPECT_EQ(stats.imu_scans, 0U);
  EXPECT_EQ(stats.lidar_only_scans, 0U);
  EXPECT_NEAR(stats.preintegrated_seconds, 3.0, 1e-12);
}

// One registered pose does not observe velocity: it is re-derived from the
// registered poses of two consecutive scans, and the biases stay at zero. The
// StaticMap returns no neighbours, so registration returns the dead-reckoned
// pose and the numbers below follow from the kinematics alone.
TEST(Slam, DeadReckoningUpdateDerivesVelocityFromRegisteredPoses) {
  auto logger = makeSilentLogger();
  auto map = std::make_shared<StaticMap>();
  mslam::Slam slam(logger, deadReckoningConfig(), map);

  // The first sample fixes the gravity alignment: keep it level (ax = 0).
  msensor::IMUData imu{};
  imu.az = k_gravity_mps2;
  const auto feed = [&](std::uint64_t seconds, float ax) {
    imu.ax = ax;
    imu.header.timestamp = seconds * 1'000'000'000ULL;
    slam.Predict(imu);
  };

  // ax = 1 m/s^2 from 1 s on. At 2 s: x = 0.5, v = 1. At 4 s dead reckoning
  // alone gives x = 4.5, v = 3.
  feed(1, 0.0F);
  feed(2, 1.0F);
  slam.Update(msensor::Scan3DI{});
  // First scan: no previous pose, the dead-reckoned velocity is kept.
  EXPECT_NEAR(slam.state().position.x(), 0.5, 1e-9);
  EXPECT_NEAR(slam.state().velocity.x(), 1.0, 1e-9);

  feed(3, 1.0F);
  feed(4, 1.0F);
  slam.Update(msensor::Scan3DI{});

  // Registered poses 0.5 m and 4.5 m, 2 s apart: 2 m/s, not the 3 m/s the
  // integration reached.
  const auto &state = slam.state();
  EXPECT_NEAR(state.position.x(), 4.5, 1e-9);
  EXPECT_NEAR(state.velocity.x(), 2.0, 1e-9);
  // The sample's g is a float: gravity cancels to ~1e-7 m/s^2, not exactly.
  EXPECT_NEAR(state.velocity.y(), 0.0, 1e-5);
  EXPECT_NEAR(state.velocity.z(), 0.0, 1e-5);
  EXPECT_DOUBLE_EQ(state.gyro_bias.norm(), 0.0);
  EXPECT_DOUBLE_EQ(state.accel_bias.norm(), 0.0);
}

// Without integrated IMU time the dead-reckoning mode registers LiDAR-only too.
TEST(Slam, DeadReckoningUpdateWithoutImuDataFallsBackToLidarOnly) {
  auto logger = makeSilentLogger();
  auto map = std::make_shared<StaticMap>();
  mslam::Slam slam(logger, deadReckoningConfig(), map);

  msensor::IMUData imu{};
  imu.az = k_gravity_mps2;
  imu.header.timestamp = 1'000'000'000ULL;
  slam.Predict(imu); // only seeds the clock: nothing integrated
  slam.Update(msensor::Scan3DI{});

  EXPECT_EQ(slam.registrationStats().dead_reckoning_scans, 0U);
  EXPECT_EQ(slam.registrationStats().imu_scans, 0U);
  EXPECT_EQ(slam.registrationStats().lidar_only_scans, 1U);
}

// A scan without integrated IMU time registers LiDAR-only even with the IMU
// enabled, and resets the IMU state.
TEST(Slam, UpdateWithoutImuDataFallsBackToLidarOnly) {
  auto logger = makeSilentLogger();
  auto map = std::make_shared<StaticMap>();
  mslam::SlamConfiguration config;
  config.with_imu = true;
  mslam::Slam slam(logger, config, map);

  msensor::IMUData imu{};
  imu.az = k_gravity_mps2;
  imu.header.timestamp = 1'000'000'000ULL;
  slam.Predict(imu); // only seeds the clock: nothing integrated
  slam.Update(msensor::Scan3DI{});

  EXPECT_EQ(slam.registrationStats().imu_scans, 0U);
  EXPECT_EQ(slam.registrationStats().lidar_only_scans, 1U);
}

// Predict runs at the IMU rate: its timing and state lines are debug-level.
TEST(Slam, PredictLogsOnlyAtDebugLevel) {
  const auto run = [](spdlog::level::level_enum level) {
    std::ostringstream out;
    auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(out);
    auto logger = std::make_shared<spdlog::logger>("predict_log_test", sink);
    logger->set_level(spdlog::level::off); // construction logs at info
    auto map = std::make_shared<StaticMap>();
    mslam::Slam slam(logger, mslam::SlamConfiguration{}, map);
    logger->set_level(level);

    msensor::IMUData imu{};
    imu.az = k_gravity_mps2;
    for (std::uint64_t i = 1; i <= 3; ++i) {
      imu.header.timestamp = i * 5'000'000ULL;
      slam.Predict(imu);
    }
    return out.str();
  };

  // One-off events (gravity alignment) still log at info, the per-sample
  // timing and state lines do not.
  const auto info_output = run(spdlog::level::info);
  EXPECT_EQ(info_output.find("Slam::Predict elapsed"), std::string::npos);
  EXPECT_EQ(info_output.find("State: pos="), std::string::npos);
  const auto debug_output = run(spdlog::level::debug);
  EXPECT_NE(debug_output.find("Slam::Predict elapsed"), std::string::npos);
  EXPECT_NE(debug_output.find("State: pos="), std::string::npos);
}

// The per-scan update keeps its info-level timing.
TEST(Slam, UpdateLogsTimingAtInfoLevel) {
  std::ostringstream out;
  auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(out);
  auto logger = std::make_shared<spdlog::logger>("update_log_test", sink);
  logger->set_level(spdlog::level::info);
  auto map = std::make_shared<StaticMap>();
  mslam::Slam slam(logger, mslam::SlamConfiguration{}, map);
  out.str("");

  slam.Update(msensor::Scan3DI{});
  EXPECT_NE(out.str().find("Slam::Update elapsed"), std::string::npos);
}

// Constructs a Slam on `map` and returns what it logged at warn level. The
// constructor's other warnings (ResetPose) are filtered out by the caller.
std::string
constructAndCaptureWarnings(const mslam::SlamConfiguration &config,
                            const std::shared_ptr<mslam::IMap> &map) {
  std::ostringstream out;
  auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(out);
  auto logger = std::make_shared<spdlog::logger>("gate_reach_test", sink);
  logger->set_level(spdlog::level::warn);
  mslam::Slam slam(logger, config, map);
  return out.str();
}

constexpr const char *k_reach_warning = "exceeds the voxel map search radius";

// The map's search radius is the one the Slam is built on: the voxel size and
// the radius come from the VoxelHashMap, here 0.1 m voxels with radius 1.
std::shared_ptr<mslam::IMap> voxelMapWithRadius(float voxel_size, int radius) {
  auto map = std::make_shared<mslam::VoxelHashMap>(voxel_size, 5);
  map->setNumAdjacentVoxelSearch(radius);
  return map;
}

TEST(Slam, WarnsWhenGateExceedsVoxelMapSearchReach) {
  mslam::SlamConfiguration config;
  config.parameters.max_correspondence_distance = 0.3F; // reach is 0.1 m

  const auto warnings =
      constructAndCaptureWarnings(config, voxelMapWithRadius(0.1F, 1));
  EXPECT_NE(warnings.find(k_reach_warning), std::string::npos) << warnings;
}

TEST(Slam, DoesNotWarnWhenGateIsWithinVoxelMapSearchReach) {
  mslam::SlamConfiguration config;
  config.parameters.max_correspondence_distance = 0.1F; // equal to the reach

  const auto warnings =
      constructAndCaptureWarnings(config, voxelMapWithRadius(0.1F, 1));
  EXPECT_EQ(warnings.find(k_reach_warning), std::string::npos) << warnings;

  // Wider radius: 2 * 0.1 m = 0.2 m covers a 0.2 m gate.
  config.parameters.max_correspondence_distance = 0.2F;
  const auto wider =
      constructAndCaptureWarnings(config, voxelMapWithRadius(0.1F, 2));
  EXPECT_EQ(wider.find(k_reach_warning), std::string::npos) << wider;
}

TEST(Slam, WarnsForNonVoxelMapUsingResolutionAndOneVoxel) {
  mslam::SlamConfiguration config;
  config.parameters.max_correspondence_distance = 0.3F;
  config.map_parameters.resolution = 0.1F;

  const auto warnings =
      constructAndCaptureWarnings(config, std::make_shared<StaticMap>());
  EXPECT_NE(warnings.find(k_reach_warning), std::string::npos) << warnings;

  // Default resolution 0.2 m covers the default 0.1 m gate: no warning.
  mslam::SlamConfiguration default_config;
  default_config.parameters.max_correspondence_distance = 0.1F;
  const auto quiet = constructAndCaptureWarnings(default_config,
                                                 std::make_shared<StaticMap>());
  EXPECT_EQ(quiet.find(k_reach_warning), std::string::npos) << quiet;
}

// --- resetTo() and changeFrame() -------------------------------------------

// A pose with roll, pitch and yaw all away from zero, so that a tilt written
// or kept wrongly shows.
const Eigen::Affine3d k_tilted_pose =
    mslam::toAffine(0.2, -0.1, 0.05, 0.1, -0.08, 0.4);

// What an accelerometer at rest at `pose` reads, in m/s^2: R^T (0, 0, g).
Eigen::Vector3d restingForce(const Eigen::Affine3d &pose) {
  const Eigen::Matrix3d R = pose.linear();
  return R.transpose() * Eigen::Vector3d(0.0, 0.0, k_gravity_mps2);
}

msensor::IMUData
makeSample(std::uint64_t timestamp_ns, const Eigen::Vector3d &force,
           const Eigen::Vector3d &gyro = Eigen::Vector3d::Zero()) {
  msensor::IMUData imu{};
  imu.header.timestamp = timestamp_ns;
  imu.ax = static_cast<float>(force.x());
  imu.ay = static_cast<float>(force.y());
  imu.az = static_cast<float>(force.z());
  imu.gx = static_cast<float>(gyro.x());
  imu.gy = static_cast<float>(gyro.y());
  imu.gz = static_cast<float>(gyro.z());
  return imu;
}

constexpr std::uint64_t k_ms = 1'000'000ULL;

mslam::SlamConfiguration imuConfig() {
  mslam::SlamConfiguration config;
  config.with_imu = true; // scale 1: the samples are in m/s^2
  config.parameters.reg_iterations = 10;
  return config;
}

// A VoxelHashMap of the synthetic room (floor z = -1, walls x = 3 and y = 3)
// that can be switched to answer nothing, like StaticMap: registration then
// finds no correspondences and returns its prior (for the IMU path, with the
// previous state's velocity and biases), so Update() exposes the state the
// IMU path was anchored on.
class SwitchableRoomMap final : public mslam::IMap {
public:
  /// @param floor_only keep only the floor (z = -1), which leaves x, y and
  /// yaw to the IMU factor.
  explicit SwitchableRoomMap(bool floor_only = false) : room_(0.1F, 5) {
    room_.addScan(roomPoints(400.0F, 1, 3.0F, floor_only));
  }

  static mslam::PointCloud roomPoints(float density, unsigned seed,
                                      float extent, bool floor_only) {
    mslam::PointCloud points = test::sampleRoom(density, seed, extent);
    if (floor_only) {
      std::erase_if(points, [](const mslam::Point &p) { return p.z != -1.0F; });
    }
    return points;
  }

  void setEnabled(bool enabled) { enabled_ = enabled; }

  mslam::PointCloud addScan(const mslam::PointCloud &scan) override {
    return room_.addScan(scan);
  }
  ClosestNeighbor getClosestNeighbor(const mslam::Point &query) const override {
    return enabled_ ? room_.getClosestNeighbor(query)
                    : ClosestNeighbor{query, 0.0F, 0, Eigen::Vector3f::Zero()};
  }
  std::size_t findClosestNeighbors(const mslam::Point &query,
                                   std::span<Neighbor> out) const override {
    return enabled_ ? room_.findClosestNeighbors(query, out) : 0;
  }
  const mslam::PointCloud &getPointCloudRepresentation() const override {
    return room_.getPointCloudRepresentation();
  }
  void clear() override { room_.clear(); }

private:
  mslam::VoxelHashMap room_;
  bool enabled_ = true;
};

// The room as a sensor at `pose` sees it.
mslam::Scan roomSeenFrom(const Eigen::Affine3d &pose, unsigned seed = 2,
                         bool floor_only = false) {
  mslam::Scan scan;
  scan.points = SwitchableRoomMap::roomPoints(150.0F, seed, 2.5F, floor_only);
  mslam::transformCloud(pose.inverse(), scan.points);
  return scan;
}

double angleBetween(const Eigen::Matrix3d &a, const Eigen::Matrix3d &b) {
  return Eigen::AngleAxisd(Eigen::Matrix3d(a.transpose() * b)).angle();
}

// 100 ms of a biased IMU stream (a constant specific-force offset and a yaw
// rate against a sensor that does not move) and one scan of the room from
// `pose`: leaves the state with a small but non-zero velocity and non-zero
// biases, and the IMU clock at `t0 + 100 ms`.
void runBiasedScan(mslam::Slam &slam, const Eigen::Affine3d &pose,
                   std::uint64_t t0_ns) {
  const Eigen::Vector3d force = restingForce(pose) + Eigen::Vector3d(0.3, 0, 0);
  for (std::uint64_t i = 1; i <= 20; ++i) {
    slam.Predict(
        makeSample(t0_ns + i * 5 * k_ms, force, Eigen::Vector3d(0, 0, 0.05)));
  }
  slam.Update(roomSeenFrom(pose));
}

// A slam at `pose` that has registered one biased scan.
std::unique_ptr<mslam::Slam>
makeWarmSlam(const std::shared_ptr<SwitchableRoomMap> &map,
             const mslam::SlamConfiguration &config = imuConfig()) {
  auto slam = std::make_unique<mslam::Slam>(makeSilentLogger(), config, map);
  slam->resetTo(k_tilted_pose, 0);
  runBiasedScan(*slam, k_tilted_pose, 0);
  return slam;
}

const Eigen::Affine3d k_other_pose =
    mslam::toAffine(1.0, 2.0, 0.3, -0.05, 0.07, -1.0);

TEST(SlamResetTo, PutsTheStateAtThePoseWithZeroVelocity) {
  auto map = std::make_shared<SwitchableRoomMap>();
  auto slam = makeWarmSlam(map);
  ASSERT_GT(slam->state().velocity.norm(), 1e-3);

  slam->resetTo(k_other_pose, 100 * k_ms);

  EXPECT_NEAR((slam->getTransform().matrix() - k_other_pose.matrix()).norm(),
              0.0, 1e-12);
  EXPECT_EQ(slam->state().rotation,
            mslam::rotationToEuler(Eigen::Matrix3d(k_other_pose.linear())));
  EXPECT_EQ(slam->state().velocity, Eigen::Vector3d::Zero());
}

TEST(SlamResetTo, KeepsTheBiasesAndRestartsThePreintegratorWithThem) {
  auto map = std::make_shared<SwitchableRoomMap>();
  auto slam = makeWarmSlam(map);
  const Eigen::Vector3d gyro_bias = slam->state().gyro_bias;
  const Eigen::Vector3d accel_bias = slam->state().accel_bias;
  ASSERT_GT(gyro_bias.norm(), 0.0);
  ASSERT_GT(accel_bias.norm(), 0.0);

  // Something to throw away: samples integrated since the scan.
  slam->Predict(makeSample(105 * k_ms, restingForce(k_tilted_pose)));
  slam->Predict(makeSample(110 * k_ms, restingForce(k_tilted_pose)));
  ASSERT_GT(slam->preintegrator().deltaTime(), 0.0);

  slam->resetTo(k_other_pose, 110 * k_ms);

  EXPECT_EQ(slam->state().gyro_bias, gyro_bias);
  EXPECT_EQ(slam->state().accel_bias, accel_bias);
  const auto pre = slam->preintegrator().preintegrated();
  EXPECT_EQ(pre.bias_gyro, gyro_bias);
  EXPECT_EQ(pre.bias_accel, accel_bias);
  EXPECT_EQ(pre.dt, 0.0);
  EXPECT_EQ(pre.delta_p, Eigen::Vector3d::Zero());
}

// ResetPose() zeroes the state's biases but not previous_state_'s (a separate,
// known issue, Step 4d); resetTo() must follow the state's biases and not
// those stale ones.
TEST(SlamResetTo, FollowsTheStatesBiasesNotAStalePreviousState) {
  auto map = std::make_shared<SwitchableRoomMap>();
  auto slam = makeWarmSlam(map);
  ASSERT_GT(slam->state().gyro_bias.norm(), 0.0);

  slam->ResetPose();
  slam->resetTo(k_other_pose);

  EXPECT_EQ(slam->state().gyro_bias, Eigen::Vector3d::Zero());
  EXPECT_EQ(slam->state().accel_bias, Eigen::Vector3d::Zero());
  const auto pre = slam->preintegrator().preintegrated();
  EXPECT_EQ(pre.bias_gyro, Eigen::Vector3d::Zero());
  EXPECT_EQ(pre.bias_accel, Eigen::Vector3d::Zero());
}

TEST(SlamResetTo, TheNextImuSampleDoesNotOverwriteRollAndPitch) {
  // The accelerometer of a sensor that ResetPose() left alone aligns on its
  // first sample and overwrites roll and pitch.
  const Eigen::Vector3d elsewhere(k_gravity_mps2, 0.0, 0.0);
  {
    auto map = std::make_shared<StaticMap>();
    mslam::Slam fresh(makeSilentLogger(), imuConfig(), map);
    fresh.Predict(makeSample(5 * k_ms, elsewhere));
    EXPECT_GT((fresh.state().rotation -
               mslam::rotationToEuler(Eigen::Matrix3d(k_tilted_pose.linear())))
                  .norm(),
              0.1);
  }

  // After resetTo() the alignment is done: a sample whose force points
  // somewhere else leaves the rotation as it is, bit for bit.
  auto map = std::make_shared<StaticMap>();
  mslam::Slam slam(makeSilentLogger(), imuConfig(), map);
  slam.resetTo(k_tilted_pose, 0);
  const Eigen::Vector3d rotation = slam.state().rotation;
  slam.Predict(makeSample(5 * k_ms, elsewhere));
  slam.Predict(makeSample(10 * k_ms, elsewhere));
  EXPECT_EQ(slam.state().rotation, rotation);
  // The sample did drive the prediction, from the reset pose.
  EXPECT_GT((slam.state().position - k_tilted_pose.translation()).norm(), 1e-6);
}

// The timestamp is where the IMU clock is put: the first sample integrates
// the interval from it. A world acceleration of (1, 0, 0) for 0.5 s from rest
// moves the sensor by 0.125 m along x.
TEST(SlamResetTo, TheFirstSampleIntegratesFromTheGivenTimestamp) {
  const Eigen::Matrix3d R = k_tilted_pose.linear();
  const Eigen::Vector3d force =
      R.transpose() * Eigen::Vector3d(1.0, 0.0, k_gravity_mps2);
  auto map = std::make_shared<StaticMap>();

  mslam::Slam stamped(makeSilentLogger(), imuConfig(), map);
  stamped.resetTo(k_tilted_pose, 1000 * k_ms);
  stamped.Predict(makeSample(1500 * k_ms, force));
  EXPECT_NEAR(stamped.preintegrator().deltaTime(), 0.5, 1e-12);
  EXPECT_NEAR((stamped.state().position - k_tilted_pose.translation() -
               Eigen::Vector3d(0.125, 0.0, 0.0))
                  .norm(),
              0.0, 1e-5);
  EXPECT_NEAR(
      (stamped.state().velocity - Eigen::Vector3d(0.5, 0.0, 0.0)).norm(), 0.0,
      1e-5);

  // Without it the clock is cleared, as at seeding: the first sample only
  // seeds the clock and the interval up to it is skipped.
  mslam::Slam unstamped(makeSilentLogger(), imuConfig(), map);
  unstamped.resetTo(k_tilted_pose);
  unstamped.Predict(makeSample(1500 * k_ms, force));
  EXPECT_EQ(unstamped.preintegrator().deltaTime(), 0.0);
  EXPECT_EQ(unstamped.state().position, k_tilted_pose.translation());
  unstamped.Predict(makeSample(2000 * k_ms, force));
  EXPECT_NEAR(unstamped.preintegrator().deltaTime(), 0.5, 1e-12);
  EXPECT_NEAR((unstamped.state().position - k_tilted_pose.translation() -
               Eigen::Vector3d(0.125, 0.0, 0.0))
                  .norm(),
              0.0, 1e-5);
}

// Without resetTo() anchoring the previous state, the first IMU-path update
// anchors it at the predicted end state (the old behaviour for a reset, which
// is right for seeding, where nothing happened since). Dead reckoning
// differences the registered pose against that anchor, so it shows: 0.125 m
// in 0.5 s is 0.25 m/s from the reset state, but 0.5 m/s (the dead-reckoned
// velocity) against a predicted-state anchor.
TEST(SlamResetTo, DeadReckoningVelocityIsRelativeToTheResetState) {
  const Eigen::Matrix3d R = k_tilted_pose.linear();
  const Eigen::Vector3d force =
      R.transpose() * Eigen::Vector3d(1.0, 0.0, k_gravity_mps2);
  auto map = std::make_shared<StaticMap>();
  auto config = imuConfig();
  config.parameters.imu_fusion = mslam::ImuFusion::DeadReckoning;
  mslam::Slam slam(makeSilentLogger(), config, map);

  slam.resetTo(k_tilted_pose, 1000 * k_ms);
  slam.Predict(makeSample(1500 * k_ms, force));
  slam.Update(msensor::Scan3DI{});

  EXPECT_EQ(slam.registrationStats().dead_reckoning_scans, 1U);
  EXPECT_NEAR((slam.state().velocity - Eigen::Vector3d(0.25, 0.0, 0.0)).norm(),
              0.0, 1e-5);
}

// The same for the preintegration factor, on a real map. The scan sees only
// the floor, so it leaves x, y and yaw to the IMU factor. A world acceleration
// of (1, 0, 0) for 0.5 s from rest moves the sensor by 0.125 m along x from the
// reset state. Had the previous state been anchored at the predicted end
// state, the factor would relate the scan to a point 0.125 m further along
// and drag the sensor much farther (0.5 m, measured with that variant).
TEST(SlamResetTo, TheFirstImuFactorStartsAtTheResetState) {
  auto map = std::make_shared<SwitchableRoomMap>(/*floor_only=*/true);
  mslam::Slam slam(makeSilentLogger(), imuConfig(), map);
  slam.resetTo(k_tilted_pose, 1000 * k_ms);
  const Eigen::Matrix3d R = k_tilted_pose.linear();
  const Eigen::Vector3d force =
      R.transpose() * Eigen::Vector3d(1.0, 0.0, k_gravity_mps2);
  for (std::uint64_t i = 1; i <= 100; ++i) {
    slam.Predict(makeSample(1000 * k_ms + i * 5 * k_ms, force));
  }
  ASSERT_NEAR(slam.preintegrator().deltaTime(), 0.5, 1e-9);

  slam.Update(roomSeenFrom(k_tilted_pose, 2, /*floor_only=*/true));

  EXPECT_EQ(slam.registrationStats().imu_scans, 1U);
  EXPECT_NEAR(slam.state().position.x() - k_tilted_pose.translation().x(),
              0.125, 5e-3);
}

// --- changeFrame() ----------------------------------------------------------

// A yaw and a translation: the transform between two z-up frames.
const Eigen::Affine3d k_new_from_old =
    mslam::toAffine(5.0, -3.0, 0.7, 0, 0, 1.1);

void expectSameStateIn(const mslam::Slam &moved, const mslam::Slam &original,
                       const Eigen::Affine3d &T_new_old, double tolerance) {
  EXPECT_NEAR((moved.getTransform().matrix() -
               (T_new_old * original.getTransform()).matrix())
                  .norm(),
              0.0, tolerance);
  const Eigen::Matrix3d R_T = T_new_old.linear();
  EXPECT_NEAR((moved.state().velocity - R_T * original.state().velocity).norm(),
              0.0, tolerance);
  EXPECT_EQ(moved.state().gyro_bias, original.state().gyro_bias);
  EXPECT_EQ(moved.state().accel_bias, original.state().accel_bias);
}

// Two identical histories; one is moved to the new frame. The same IMU samples
// then have to give the transformed trajectory, with a non-zero velocity, a
// non-zero bias and a rotation in motion.
TEST(SlamChangeFrame, PredictionContinuesAsTheTransformedTrajectory) {
  auto map_a = std::make_shared<SwitchableRoomMap>();
  auto map_b = std::make_shared<SwitchableRoomMap>();
  auto a = makeWarmSlam(map_a);
  auto b = makeWarmSlam(map_b);
  ASSERT_GT(a->state().velocity.norm(), 1e-3);
  ASSERT_GT(a->state().gyro_bias.norm(), 0.0);
  ASSERT_GT(a->state().accel_bias.norm(), 0.0);
  expectSameStateIn(*b, *a, Eigen::Affine3d::Identity(), 0.0);

  b->changeFrame(k_new_from_old);
  expectSameStateIn(*b, *a, k_new_from_old, 1e-9);

  const Eigen::Vector3d force =
      restingForce(k_tilted_pose) + Eigen::Vector3d(0.8, -0.4, 0.2);
  for (std::uint64_t i = 1; i <= 40; ++i) {
    const auto sample = makeSample(100 * k_ms + i * 5 * k_ms, force,
                                   Eigen::Vector3d(0.2, -0.1, 0.4));
    a->Predict(sample);
    b->Predict(sample);
    expectSameStateIn(*b, *a, k_new_from_old, 1e-9);
  }
  // The trajectory did move: the check above is not about a standing sensor.
  EXPECT_GT(
      (a->getTransform().translation() - k_tilted_pose.translation()).norm(),
      1e-3);
}

// The previous state is moved too: the IMU path registers (here against a map
// that answers nothing, so the result is the prior with the previous state's
// velocity), and dead reckoning differences poses against it.
TEST(SlamChangeFrame, ThePreviousStateIsMovedToo) {
  for (const auto fusion : {mslam::ImuFusion::PreintegrationFactor,
                            mslam::ImuFusion::DeadReckoning}) {
    auto config = imuConfig();
    config.parameters.imu_fusion = fusion;
    auto map_a = std::make_shared<SwitchableRoomMap>();
    auto map_b = std::make_shared<SwitchableRoomMap>();
    auto a = makeWarmSlam(map_a, config);
    auto b = makeWarmSlam(map_b, config);
    map_a->setEnabled(false);
    map_b->setEnabled(false);

    b->changeFrame(k_new_from_old);
    const Eigen::Vector3d force =
        restingForce(k_tilted_pose) + Eigen::Vector3d(0.5, 0.3, 0.0);
    for (std::uint64_t i = 1; i <= 20; ++i) {
      const auto sample = makeSample(100 * k_ms + i * 5 * k_ms, force,
                                     Eigen::Vector3d(0.0, 0.0, 0.3));
      a->Predict(sample);
      b->Predict(sample);
    }
    a->Update(msensor::Scan3DI{});
    b->Update(msensor::Scan3DI{});

    SCOPED_TRACE(fusion == mslam::ImuFusion::DeadReckoning ? "dead reckoning"
                                                           : "preintegration");
    EXPECT_EQ(b->registrationStats().first_round_scans,
              a->registrationStats().first_round_scans);
    EXPECT_EQ(a->registrationStats().lidar_only_scans, 0U);
    expectSameStateIn(*b, *a, k_new_from_old, 1e-9);
    EXPECT_GT(a->state().velocity.norm(), 1e-3);
  }
}

TEST(SlamChangeFrame, TheIdentityChangesNothing) {
  auto map = std::make_shared<SwitchableRoomMap>();
  auto slam = makeWarmSlam(map);
  const mslam::SlamState before = slam->state();
  slam->changeFrame(Eigen::Affine3d::Identity());
  EXPECT_NEAR((slam->state().position - before.position).norm(), 0.0, 1e-15);
  EXPECT_NEAR((slam->state().rotation - before.rotation).norm(), 0.0, 1e-14);
  EXPECT_EQ(slam->state().velocity, before.velocity);
}

std::string changeFrameWarnings(const Eigen::Affine3d &T) {
  std::ostringstream out;
  auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(out);
  auto logger = std::make_shared<spdlog::logger>("change_frame_test", sink);
  logger->set_level(spdlog::level::off); // construction logs
  auto map = std::make_shared<StaticMap>();
  mslam::Slam slam(logger, imuConfig(), map);
  logger->set_level(spdlog::level::warn);
  slam.changeFrame(T);
  return out.str();
}

TEST(SlamChangeFrame, WarnsWhenTheTransformTiltsGravity) {
  EXPECT_EQ(changeFrameWarnings(k_new_from_old), "");
  // 0.5 deg: below the warning threshold.
  EXPECT_EQ(changeFrameWarnings(mslam::toAffine(0, 0, 0, 0.0087, 0.0, 1.0)),
            "");
  // 5 deg.
  const auto warning =
      changeFrameWarnings(mslam::toAffine(0, 0, 0, 0.0873, 0.0, 1.0));
  EXPECT_NE(warning.find("tilts the z axis"), std::string::npos) << warning;
}

} // namespace
