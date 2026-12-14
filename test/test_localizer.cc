// Localizer: the states and their transitions, with a scripted aligner and
// synthetic IMU samples and stamps (no pipeline, no clock). One test at the end
// puts the real InitialAligner behind the interface on a tiny room.
#include "mslam/map/LocalizationMap.hh"
#include "mslam/slam/ImuMath.hh"
#include "mslam/slam/localization/InitialAligner.hh"
#include "mslam/slam/localization/Localizer.hh"

#include <Eigen/Dense>
#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include <cmath>
#include <deque>
#include <memory>
#include <random>
#include <type_traits>
#include <vector>

namespace {

using namespace mslam;

constexpr std::uint64_t kMs = 1'000'000ULL;
constexpr double kGravity = 9.80665;

std::shared_ptr<spdlog::logger> silentLogger() {
  auto logger = spdlog::default_logger();
  logger->set_level(spdlog::level::off);
  return logger;
}

// --- the fake aligner -------------------------------------------------------

struct Call {
  std::size_t window_points = 0;
  Eigen::Vector3d force = Eigen::Vector3d::Zero();
  AlignmentHint hint;
  const void *fine = nullptr;
  const void *coarse = nullptr;
};

// Shared between the test and the fake the Localizer owns.
struct Script {
  std::deque<InitialAlignment> results; // consumed in order
  InitialAlignment fallback;            // then this one, forever
  std::vector<Call> calls;
};

class FakeAligner : public IInitialAligner {
public:
  explicit FakeAligner(std::shared_ptr<Script> script)
      : script_(std::move(script)) {}

  InitialAlignment align(const IMap &fine, const VoxelHashMap &coarse,
                         const PointCloud &window,
                         const Eigen::Vector3d &specific_force,
                         const AlignmentHint &hint) override {
    script_->calls.push_back(
        {window.size(), specific_force, hint, &fine, &coarse});
    if (script_->results.empty()) {
      return script_->fallback;
    }
    InitialAlignment result = std::move(script_->results.front());
    script_->results.pop_front();
    return result;
  }

private:
  std::shared_ptr<Script> script_;
};

InitialAlignment rejection(AlignmentReason reason) {
  InitialAlignment alignment;
  alignment.reason = reason;
  return alignment;
}

Eigen::Affine3d poseAt(double x, double y, double z, double heading = 0.0) {
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  pose.linear() =
      Eigen::AngleAxisd(heading, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  pose.translation() = Eigen::Vector3d(x, y, z);
  return pose;
}

InitialAlignment acceptance(const Eigen::Affine3d &pose) {
  InitialAlignment alignment;
  alignment.reason = AlignmentReason::Accepted;
  alignment.has_pose = true;
  alignment.pose = pose;
  alignment.fit.valid = true;
  alignment.fit.matched = 9000;
  alignment.fit.points = 10000;
  alignment.fit.rms_m = 0.01;
  return alignment;
}

AlignmentHint hintAt(double x, double y, double z, double heading,
                     double position_sigma = 0.5, double heading_sigma = 0.26) {
  AlignmentHint hint;
  hint.pose = {x, y, z, heading};
  hint.position_sigma = position_sigma;
  hint.heading_sigma = heading_sigma;
  return hint;
}

// A few points are enough: the fake never looks at them.
std::shared_ptr<const PointCloud> tinyMapCloud() {
  auto cloud = std::make_shared<PointCloud>();
  for (int i = 0; i < 20; ++i) {
    for (int j = 0; j < 20; ++j) {
      cloud->emplace_back(0.1F * static_cast<float>(i),
                          0.1F * static_cast<float>(j), 0.0F, 100.0F);
    }
  }
  return cloud;
}

LocalizationMap tinyMap(bool with_coarse = true) {
  LocalizationMapParameters parameters;
  parameters.voxel_size = 0.1F;
  parameters.max_points_per_voxel = 2;
  parameters.search_radius = 1;
  if (with_coarse) {
    parameters.coarse = CoarseMapParameters{0.25F, 4, 2};
  }
  return LocalizationMap::forStartup({tinyMapCloud()}, parameters);
}

RegistrationFit fitOf(double matched_fraction, double rms_m) {
  RegistrationFit fit;
  fit.valid = true;
  fit.points = 1000;
  fit.matched = static_cast<std::size_t>(std::llround(matched_fraction * 1000));
  fit.rms_m = rms_m;
  return fit;
}
const RegistrationFit kGoodFit = fitOf(0.95, 0.01);
const RegistrationFit kBadFit = fitOf(0.2, 0.2);

// --- IMU samples ------------------------------------------------------------

msensor::IMUData sampleAt(std::uint64_t stamp, float gz, float az, float ax) {
  msensor::IMUData sample{};
  sample.header.timestamp = stamp;
  sample.gz = gz;
  sample.az = az;
  sample.ax = ax;
  return sample;
}

using Samples = std::vector<msensor::IMUData>;

Samples join(Samples a, const Samples &b) {
  a.insert(a.end(), b.begin(), b.end());
  return a;
}

class LocalizerTest : public ::testing::Test {
protected:
  static constexpr std::size_t kScanPoints = 7;
  static constexpr std::uint64_t kScanPeriod = 50 * kMs;
  static constexpr std::uint64_t kSamplePeriod = 5 * kMs;

  LocalizerTest() {
    // Small counts, so the tests stay short. Everything else is the default.
    parameters_.init_scans = 3;
    parameters_.init_attempts = 3;
    parameters_.still_motion_samples = 3;
    parameters_.lost_scans = 3;
    parameters_.recover_scans = 2;
    parameters_.lost_timeout_s = 1.0;
    script_->fallback = rejection(AlignmentReason::HighRms);
  }

  void make(std::vector<AlignmentHint> hints = {hintAt(1.0, 2.0, 0.5, 0.7)}) {
    localizer_ = std::make_unique<Localizer>(
        tinyMap(), std::make_unique<FakeAligner>(script_), parameters_,
        std::move(hints), kGravity, silentLogger());
  }

  // n samples 5 ms apart, continuing the clock.
  Samples samples(int n, float gz, float az, float ax = 0.0F) {
    Samples out;
    for (int i = 0; i < n; ++i) {
      imu_ns_ += kSamplePeriod;
      out.push_back(sampleAt(imu_ns_, gz, az, ax));
    }
    return out;
  }
  Samples still(int n) { return samples(n, 0.0F, 1.0F); }
  Samples gyroMoving(int n) { return samples(n, 0.2F, 1.0F); }
  Samples accelMoving(int n) { return samples(n, 0.0F, 1.1F); }

  LocalizerDecision feed(const Samples &imu) {
    end_ns_ += kScanPeriod;
    PointCloud cloud;
    for (std::size_t i = 0; i < kScanPoints; ++i) {
      cloud.emplace_back(static_cast<float>(i), 0.0F, 0.0F, 1.0F);
    }
    return localizer_->onScan(imu, cloud, end_ns_);
  }
  LocalizerDecision stillScan() { return feed(still(8)); }

  TrackTransition track(const RegistrationFit &fit, std::uint64_t end_ns = 0) {
    if (end_ns == 0) {
      end_ns_ += kScanPeriod;
      end_ns = end_ns_;
    }
    return localizer_->onTracked(fit, poseAt(tracked_x_ += 0.1, 0, 0), end_ns);
  }

  // The window fills (3 still scans) and the aligner accepts.
  LocalizerDecision accept(const Eigen::Affine3d &pose = poseAt(5, 6, 1, 0.4)) {
    script_->results.push_back(acceptance(pose));
    EXPECT_EQ(stillScan().outcome, LocalizerOutcome::Collecting);
    EXPECT_EQ(stillScan().outcome, LocalizerOutcome::Collecting);
    return stillScan();
  }
  void toTrackingPending() {
    ASSERT_EQ(accept().outcome, LocalizerOutcome::Accepted);
  }
  void toTracking() {
    toTrackingPending();
    ASSERT_EQ(stillScan().outcome, LocalizerOutcome::Confirmed);
  }
  void toLost() {
    toTracking();
    for (unsigned i = 0; i < parameters_.lost_scans; ++i) {
      track(kBadFit);
    }
    ASSERT_EQ(localizer_->state(), LocalizationState::Lost);
  }
  void toWaiting() {
    // SearchTooLarge from every hint: a new window cannot change it.
    for (std::size_t i = 0; i < localizer_->hints().size(); ++i) {
      script_->results.push_back(rejection(AlignmentReason::SearchTooLarge));
    }
    stillScan();
    stillScan();
    ASSERT_EQ(stillScan().outcome, LocalizerOutcome::GaveUp);
    ASSERT_EQ(localizer_->state(), LocalizationState::WaitingForPose);
  }

  LocalizationParameters parameters_;
  std::shared_ptr<Script> script_ = std::make_shared<Script>();
  std::unique_ptr<Localizer> localizer_;
  std::uint64_t imu_ns_ = 1'000 * kMs;
  std::uint64_t end_ns_ = 1'000 * kMs;
  double tracked_x_ = 0.0;
};

// --- construction ------------------------------------------------------------

TEST_F(LocalizerTest, StartsInitializingWithTheMapAndNoHistory) {
  make();
  EXPECT_EQ(localizer_->state(), LocalizationState::Initializing);
  EXPECT_TRUE(localizer_->wantsScan());
  EXPECT_FALSE(localizer_->lastScanTracked());
  EXPECT_EQ(localizer_->attempts(), 0U);
  EXPECT_FALSE(localizer_->lastAlignment().has_value());
  EXPECT_FALSE(localizer_->lastGoodPose().has_value());
  EXPECT_FALSE(localizer_->acceptedAtNs().has_value());
  EXPECT_TRUE(localizer_->map().hasCoarseMap());
  EXPECT_EQ(localizer_->hints().size(), 1U);
}

TEST_F(LocalizerTest, BadConstructionArgumentsAreRefused) {
  const auto build = [&](LocalizationMap map,
                         std::unique_ptr<IInitialAligner> aligner,
                         const LocalizationParameters &parameters,
                         std::vector<AlignmentHint> hints, double scale,
                         std::shared_ptr<spdlog::logger> logger) {
    return Localizer(std::move(map), std::move(aligner), parameters,
                     std::move(hints), scale, std::move(logger));
  };
  const auto fake = [&] { return std::make_unique<FakeAligner>(script_); };
  const std::vector<AlignmentHint> good{hintAt(0, 0, 0, 0)};

  EXPECT_NO_THROW(
      build(tinyMap(), fake(), parameters_, good, kGravity, silentLogger()));
  EXPECT_THROW(
      build(tinyMap(), nullptr, parameters_, good, kGravity, silentLogger()),
      std::invalid_argument);
  EXPECT_THROW(build(tinyMap(), fake(), parameters_, good, kGravity, nullptr),
               std::invalid_argument);
  EXPECT_THROW(build(tinyMap(false), fake(), parameters_, good, kGravity,
                     silentLogger()),
               std::invalid_argument);
  EXPECT_THROW(
      build(tinyMap(), fake(), parameters_, {}, kGravity, silentLogger()),
      std::invalid_argument);
  for (const AlignmentHint &bad :
       {hintAt(std::nan(""), 0, 0, 0), hintAt(0, 0, 0, INFINITY),
        hintAt(0, 0, 0, 0, -0.1, 0.1), hintAt(0, 0, 0, 0, 0.1, -0.1),
        hintAt(0, 0, 0, 0, std::nan(""), 0.1)}) {
    EXPECT_THROW(build(tinyMap(), fake(), parameters_, {good[0], bad}, kGravity,
                       silentLogger()),
                 std::invalid_argument);
  }
  for (const double scale : {0.0, -1.0, std::nan("")}) {
    EXPECT_THROW(
        build(tinyMap(), fake(), parameters_, good, scale, silentLogger()),
        std::invalid_argument);
  }
  using Member = unsigned LocalizationParameters::*;
  for (const Member count : {&LocalizationParameters::init_scans,
                             &LocalizationParameters::init_attempts,
                             &LocalizationParameters::still_motion_samples,
                             &LocalizationParameters::lost_scans,
                             &LocalizationParameters::recover_scans}) {
    LocalizationParameters zero = parameters_;
    zero.*count = 0;
    EXPECT_THROW(build(tinyMap(), fake(), zero, good, kGravity, silentLogger()),
                 std::invalid_argument);
  }
}

TEST_F(LocalizerTest, TheAlignerIsUsedThroughTheInterface) {
  static_assert(std::is_base_of_v<IInitialAligner, InitialAligner>);
  make();
  accept();
  ASSERT_EQ(script_->calls.size(), 1U);
  // The aligner gets the Localizer's own maps.
  EXPECT_EQ(script_->calls[0].fine,
            static_cast<const void *>(&localizer_->map().map()));
  EXPECT_EQ(script_->calls[0].coarse,
            static_cast<const void *>(&localizer_->map().coarseMap()));
}

// --- the window --------------------------------------------------------------

TEST_F(LocalizerTest, TheWindowFillsAfterExactlyInitScans) {
  make();
  auto d = stillScan();
  EXPECT_EQ(d.outcome, LocalizerOutcome::Collecting);
  EXPECT_EQ(d.window_scans, 1U);
  d = stillScan();
  EXPECT_EQ(d.outcome, LocalizerOutcome::Collecting);
  EXPECT_EQ(d.window_scans, 2U);
  EXPECT_TRUE(script_->calls.empty());
  EXPECT_EQ(localizer_->attempts(), 0U);

  d = stillScan();
  EXPECT_EQ(d.outcome, LocalizerOutcome::Rejected);
  ASSERT_EQ(script_->calls.size(), 1U);
  EXPECT_EQ(localizer_->attempts(), 1U);
}

TEST_F(LocalizerTest, TheAlignerGetsTheWindowTheForceAndTheHint) {
  const AlignmentHint hint = hintAt(1.5, -2.0, 0.25, 0.9, 0.7, 3.5);
  make({hint});
  // Three scans of different samples: the mean is over all of them, summed in
  // order, after the scale.
  Samples all;
  for (int scan = 0; scan < 3; ++scan) {
    Samples imu = samples(4, 0.0F, 1.0F, 0.01F * static_cast<float>(scan + 1));
    all.insert(all.end(), imu.begin(), imu.end());
    feed(imu);
  }
  ASSERT_EQ(script_->calls.size(), 1U);
  const Call &call = script_->calls[0];
  EXPECT_EQ(call.window_points, 3 * kScanPoints);
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  for (const auto &s : all) {
    sum += Eigen::Vector3d(kGravity * s.ax, kGravity * s.ay, kGravity * s.az);
  }
  const Eigen::Vector3d mean = sum / static_cast<double>(all.size());
  EXPECT_EQ((call.force - mean).norm(), 0.0); // the same order, the same bits
  EXPECT_EQ(call.hint.pose.x, 1.5);
  EXPECT_EQ(call.hint.pose.y, -2.0);
  EXPECT_EQ(call.hint.pose.z, 0.25);
  EXPECT_EQ(call.hint.pose.heading, 0.9);
  EXPECT_EQ(call.hint.position_sigma, 0.7);
  EXPECT_EQ(call.hint.heading_sigma, 3.5);
}

TEST_F(LocalizerTest, TheAccelerometerScaleIsApplied) {
  parameters_.init_scans = 1;
  // Readings in g with a scale of g: 9.80665 m/s^2. With scale 1 the same
  // readings are 1 m/s^2, far from g: motion.
  localizer_ = std::make_unique<Localizer>(
      tinyMap(), std::make_unique<FakeAligner>(script_), parameters_,
      std::vector<AlignmentHint>{hintAt(0, 0, 0, 0)}, 1.0, silentLogger());
  EXPECT_EQ(feed(still(3)).outcome, LocalizerOutcome::WindowRestarted);
  // Readings already in m/s^2 with scale 1 are still.
  Samples imu;
  for (int i = 0; i < 4; ++i) {
    imu_ns_ += kSamplePeriod;
    imu.push_back(sampleAt(imu_ns_, 0.0F, static_cast<float>(kGravity), 0.0F));
  }
  EXPECT_EQ(feed(imu).outcome, LocalizerOutcome::Rejected);
  ASSERT_EQ(script_->calls.size(), 1U);
  EXPECT_NEAR(script_->calls[0].force.z(), static_cast<float>(kGravity), 1e-9);
}

// --- stillness ---

TEST_F(LocalizerTest, GyroMotionAtExactlyTheLimitRestartsTheWindow) {
  make();
  stillScan();
  stillScan();
  const auto d = feed(join(still(5), gyroMoving(3)));
  EXPECT_EQ(d.outcome, LocalizerOutcome::WindowRestarted);
  EXPECT_EQ(d.restart, WindowRestart::Motion);
  EXPECT_FALSE(d.acceptance_discarded);
  EXPECT_TRUE(script_->calls.empty());
  EXPECT_FALSE(localizer_->lastScanTracked());
}

TEST_F(LocalizerTest, OneMovingSampleFewerThanTheLimitIsStill) {
  make();
  stillScan();
  stillScan();
  const auto d = feed(join(join(still(5), gyroMoving(2)), still(1)));
  EXPECT_EQ(d.outcome, LocalizerOutcome::Rejected); // the window filled
  EXPECT_EQ(script_->calls.size(), 1U);
}

TEST_F(LocalizerTest, AccelerationMotionAtAndBelowTheLimit) {
  make();
  EXPECT_EQ(feed(join(still(5), accelMoving(2))).outcome,
            LocalizerOutcome::Collecting);
  const auto d = feed(join(still(5), accelMoving(3)));
  EXPECT_EQ(d.outcome, LocalizerOutcome::WindowRestarted);
  EXPECT_EQ(d.restart, WindowRestart::Motion);
}

TEST_F(LocalizerTest, TheAccelerationThresholdIsTheDeviationFromG) {
  parameters_.still_max_accel_deviation = 0.5;
  make();
  // 0.4 m/s^2 above and below g are still; 0.6 is moving, both ways.
  const auto run = [&](float az_g) {
    return feed(samples(3, 0.0F, az_g)).outcome;
  };
  EXPECT_EQ(run(1.0F + 0.4F / static_cast<float>(kGravity)),
            LocalizerOutcome::Collecting);
  EXPECT_EQ(run(1.0F - 0.4F / static_cast<float>(kGravity)),
            LocalizerOutcome::Collecting);
  EXPECT_EQ(run(1.0F + 0.6F / static_cast<float>(kGravity)),
            LocalizerOutcome::WindowRestarted);
  EXPECT_EQ(run(1.0F - 0.6F / static_cast<float>(kGravity)),
            LocalizerOutcome::WindowRestarted);
}

TEST_F(LocalizerTest, TheGyroThresholdIsTheNorm) {
  parameters_.still_max_gyro = 0.05;
  make();
  EXPECT_EQ(feed(samples(3, 0.04F, 1.0F)).outcome,
            LocalizerOutcome::Collecting);
  EXPECT_EQ(feed(samples(3, -0.06F, 1.0F)).outcome,
            LocalizerOutcome::WindowRestarted);
}

TEST_F(LocalizerTest, ContiguousMeansNoStillSampleBetween) {
  make();
  // moving, still, moving, still, moving, ...: never 3 in a row.
  Samples imu;
  for (int i = 0; i < 3; ++i) {
    imu = join(imu, gyroMoving(1));
    imu = join(imu, still(1));
  }
  EXPECT_EQ(feed(imu).outcome, LocalizerOutcome::Collecting);
}

TEST_F(LocalizerTest, AMovingRunCountsAcrossTheScanBoundary) {
  make();
  EXPECT_EQ(feed(join(still(5), gyroMoving(2))).outcome,
            LocalizerOutcome::Collecting);
  // The run goes on: 2 + 1 = 3 contiguous.
  const auto d = feed(join(gyroMoving(1), still(5)));
  EXPECT_EQ(d.outcome, LocalizerOutcome::WindowRestarted);
  EXPECT_EQ(d.restart, WindowRestart::Motion);
}

TEST_F(LocalizerTest, AStillSampleEndsTheRunAcrossTheScanBoundary) {
  make();
  EXPECT_EQ(feed(join(still(5), gyroMoving(2))).outcome,
            LocalizerOutcome::Collecting);
  EXPECT_EQ(feed(join(still(1), gyroMoving(2))).outcome,
            LocalizerOutcome::Collecting);
}

TEST_F(LocalizerTest, MotionDropsTheCollectedScansAndIsNotAFailedAttempt) {
  make();
  stillScan();
  stillScan();
  EXPECT_EQ(feed(gyroMoving(4)).outcome, LocalizerOutcome::WindowRestarted);
  EXPECT_EQ(localizer_->attempts(), 0U);
  EXPECT_EQ(localizer_->counters().restarts, 1U);
  EXPECT_EQ(localizer_->counters().windows_aligned, 0U);
  // The window starts over: three more scans, and the aligner gets exactly
  // those (the dropped scans and the moving scan are not in it).
  EXPECT_EQ(stillScan().window_scans, 1U);
  EXPECT_EQ(stillScan().window_scans, 2U);
  EXPECT_EQ(stillScan().outcome, LocalizerOutcome::Rejected);
  ASSERT_EQ(script_->calls.size(), 1U);
  EXPECT_EQ(script_->calls[0].window_points, 3 * kScanPoints);
}

TEST_F(LocalizerTest, MotionAfterRestartsNeverUsesUpTheAttempts) {
  make();
  for (int i = 0; i < 20; ++i) {
    EXPECT_EQ(feed(gyroMoving(4)).outcome, LocalizerOutcome::WindowRestarted);
  }
  EXPECT_EQ(localizer_->state(), LocalizationState::Initializing);
  EXPECT_EQ(localizer_->attempts(), 0U);
}

TEST_F(LocalizerTest, AGapInsideAScanRestartsTheWindow) {
  make();
  stillScan();
  Samples imu = still(4);
  imu_ns_ += 200 * kMs;
  imu = join(imu, still(4));
  const auto d = feed(imu);
  EXPECT_EQ(d.outcome, LocalizerOutcome::WindowRestarted);
  EXPECT_EQ(d.restart, WindowRestart::ImuGap);
  EXPECT_EQ(localizer_->attempts(), 0U);
}

TEST_F(LocalizerTest, AGapBetweenScansRestartsTheWindow) {
  make();
  stillScan();
  imu_ns_ += 150 * kMs; // the last sample of the scan before to the first now
  const auto d = stillScan();
  EXPECT_EQ(d.outcome, LocalizerOutcome::WindowRestarted);
  EXPECT_EQ(d.restart, WindowRestart::ImuGap);
}

TEST_F(LocalizerTest, AGapOfExactlyTheLimitIsStill) {
  make();
  stillScan();
  // The next sample comes kMaxStillImuGapNs after the last one.
  imu_ns_ += kMaxStillImuGapNs - kSamplePeriod;
  EXPECT_EQ(stillScan().outcome, LocalizerOutcome::Collecting);
  imu_ns_ += kMaxStillImuGapNs + 1 - kSamplePeriod;
  EXPECT_EQ(stillScan().outcome, LocalizerOutcome::WindowRestarted);
}

TEST_F(LocalizerTest, SamplesGoingBackwardsAreAGap) {
  make();
  Samples imu = still(4);
  std::swap(imu[1], imu[2]);
  const auto d = feed(imu);
  EXPECT_EQ(d.outcome, LocalizerOutcome::WindowRestarted);
  EXPECT_EQ(d.restart, WindowRestart::ImuGap);
}

TEST_F(LocalizerTest, AScanWithoutSamplesRestartsTheWindow) {
  make();
  stillScan();
  const auto d = feed({});
  EXPECT_EQ(d.outcome, LocalizerOutcome::WindowRestarted);
  EXPECT_EQ(d.restart, WindowRestart::NoImu);
  EXPECT_EQ(stillScan().window_scans, 1U);
}

TEST_F(LocalizerTest, AGapDoesNotCarryOverToTheNextWindow) {
  make();
  stillScan();
  imu_ns_ += 500 * kMs;
  EXPECT_EQ(stillScan().outcome, LocalizerOutcome::WindowRestarted);
  // The restart forgot the old sample: the scan after it has no gap to check.
  EXPECT_EQ(stillScan().outcome, LocalizerOutcome::Collecting);
}

// --- attempts and hints ---

TEST_F(LocalizerTest, RejectedWindowsAreFollowedByEmptyOnesUntilTheyRunOut) {
  make();
  script_->results.push_back(rejection(AlignmentReason::LowMatchedFraction));
  script_->results.push_back(rejection(AlignmentReason::Ambiguous));
  script_->results.push_back(rejection(AlignmentReason::Degenerate));

  stillScan();
  stillScan();
  auto d = stillScan();
  EXPECT_EQ(d.outcome, LocalizerOutcome::Rejected);
  EXPECT_EQ(d.attempt, 1U);
  EXPECT_EQ(d.attempts, 3U);
  EXPECT_EQ(d.reason, AlignmentReason::LowMatchedFraction);
  EXPECT_EQ(localizer_->state(), LocalizationState::Initializing);

  EXPECT_EQ(stillScan().window_scans, 1U); // the next window is empty
  stillScan();
  d = stillScan();
  EXPECT_EQ(d.outcome, LocalizerOutcome::Rejected);
  EXPECT_EQ(d.attempt, 2U);
  EXPECT_EQ(d.reason, AlignmentReason::Ambiguous);

  stillScan();
  stillScan();
  d = stillScan();
  EXPECT_EQ(d.outcome, LocalizerOutcome::GaveUp);
  EXPECT_EQ(d.attempt, 3U);
  EXPECT_EQ(d.reason, AlignmentReason::Degenerate);
  EXPECT_EQ(localizer_->state(), LocalizationState::WaitingForPose);
  EXPECT_EQ(script_->calls.size(), 3U);
  // Each window held its own scans only.
  for (const Call &call : script_->calls) {
    EXPECT_EQ(call.window_points, 3 * kScanPoints);
  }
  EXPECT_EQ(localizer_->counters().windows_aligned, 3U);
  EXPECT_EQ(localizer_->counters().gave_up, 1U);
  ASSERT_TRUE(localizer_->lastAlignment().has_value());
  EXPECT_EQ(localizer_->lastAlignment()->reason, AlignmentReason::Degenerate);
  EXPECT_FALSE(localizer_->lastScanTracked());
}

TEST_F(LocalizerTest, TheLastWindowMayStillBeAccepted) {
  make();
  script_->results.push_back(rejection(AlignmentReason::HighRms));
  script_->results.push_back(rejection(AlignmentReason::HighRms));
  script_->results.push_back(acceptance(poseAt(1, 2, 3)));
  for (int i = 0; i < 8; ++i) {
    stillScan();
  }
  const auto d = stillScan();
  EXPECT_EQ(d.outcome, LocalizerOutcome::Accepted);
  EXPECT_EQ(d.attempt, 3U);
}

TEST_F(LocalizerTest, SearchTooLargeGivesUpAtOnce) {
  make();
  script_->results.push_back(rejection(AlignmentReason::SearchTooLarge));
  stillScan();
  stillScan();
  const auto d = stillScan();
  // A new window cannot change the candidate count: waiting, not attempt 2.
  EXPECT_EQ(d.outcome, LocalizerOutcome::GaveUp);
  EXPECT_EQ(d.reason, AlignmentReason::SearchTooLarge);
  EXPECT_EQ(d.attempt, 1U);
  EXPECT_EQ(localizer_->state(), LocalizationState::WaitingForPose);
  EXPECT_EQ(script_->calls.size(), 1U);
}

TEST_F(LocalizerTest, TheHintsAreTriedInOrderAndTheFirstAcceptanceWins) {
  const AlignmentHint a = hintAt(1, 0, 0, 0), b = hintAt(2, 0, 0, 0),
                      c = hintAt(3, 0, 0, 0);
  make({a, b, c});
  script_->results.push_back(rejection(AlignmentReason::HighRms));
  script_->results.push_back(acceptance(poseAt(2, 0, 0)));
  script_->results.push_back(acceptance(poseAt(3, 0, 0))); // never asked
  stillScan();
  stillScan();
  const auto d = stillScan();
  EXPECT_EQ(d.outcome, LocalizerOutcome::Accepted);
  EXPECT_EQ(d.hint_index, 1U);
  EXPECT_EQ(d.attempt, 1U); // the whole window is one attempt
  EXPECT_EQ(d.pose.translation().x(), 2.0);
  ASSERT_EQ(script_->calls.size(), 2U);
  EXPECT_EQ(script_->calls[0].hint.pose.x, 1.0);
  EXPECT_EQ(script_->calls[1].hint.pose.x, 2.0);
  EXPECT_EQ(localizer_->attempts(), 1U);
  EXPECT_EQ(script_->results.size(), 1U);
}

TEST_F(LocalizerTest, AWindowRejectedByEveryHintIsOneAttempt) {
  make({hintAt(1, 0, 0, 0), hintAt(2, 0, 0, 0)});
  script_->results.push_back(rejection(AlignmentReason::HighRms));
  script_->results.push_back(rejection(AlignmentReason::Ambiguous));
  stillScan();
  stillScan();
  const auto d = stillScan();
  EXPECT_EQ(d.outcome, LocalizerOutcome::Rejected);
  EXPECT_EQ(d.attempt, 1U);
  EXPECT_EQ(d.reason, AlignmentReason::Ambiguous); // the last hint's
  EXPECT_EQ(script_->calls.size(), 2U);
}

TEST_F(LocalizerTest, SearchTooLargeOnOneHintOnlyIsNotFinal) {
  make({hintAt(1, 0, 0, 0), hintAt(2, 0, 0, 0)});
  script_->results.push_back(rejection(AlignmentReason::SearchTooLarge));
  script_->results.push_back(rejection(AlignmentReason::HighRms));
  stillScan();
  stillScan();
  EXPECT_EQ(stillScan().outcome, LocalizerOutcome::Rejected);

  // Both too large: nothing a new window could change.
  script_->results.push_back(rejection(AlignmentReason::SearchTooLarge));
  script_->results.push_back(rejection(AlignmentReason::SearchTooLarge));
  stillScan();
  stillScan();
  EXPECT_EQ(stillScan().outcome, LocalizerOutcome::GaveUp);
}

// --- acceptance ---

TEST_F(LocalizerTest, AcceptanceIsProvisionalAndCarriesThePoseAndTheStamp) {
  make();
  const Eigen::Affine3d pose = poseAt(5, 6, 1, 0.4);
  const auto d = accept(pose);
  EXPECT_EQ(d.outcome, LocalizerOutcome::Accepted);
  EXPECT_EQ(d.reason, AlignmentReason::Accepted);
  EXPECT_EQ((d.pose.matrix() - pose.matrix()).norm(), 0.0);
  EXPECT_EQ(d.reset_stamp_ns, end_ns_);
  // No row yet: the next scan can still discard the acceptance.
  EXPECT_TRUE(d.window_stamps.empty());
  EXPECT_EQ(d.attempt, 1U);

  EXPECT_EQ(localizer_->state(), LocalizationState::Tracking);
  EXPECT_FALSE(localizer_->lastScanTracked()); // the accepting scan: no row
  EXPECT_TRUE(localizer_->wantsScan());        // until the next scan is checked
  EXPECT_EQ(localizer_->acceptedAtNs(), d.reset_stamp_ns);
  ASSERT_TRUE(localizer_->lastGoodPose().has_value());
  EXPECT_EQ((localizer_->lastGoodPose()->matrix() - pose.matrix()).norm(), 0.0);
  EXPECT_EQ(localizer_->counters().accepted, 1U);
}

TEST_F(LocalizerTest, AStillFirstScanConfirmsTheAcceptance) {
  make();
  toTrackingPending();
  EXPECT_TRUE(localizer_->wantsScan());
  const std::uint64_t first = end_ns_ - 2 * kScanPeriod;
  const Eigen::Affine3d pose = *localizer_->lastGoodPose();
  const auto d = stillScan();
  EXPECT_EQ(d.outcome, LocalizerOutcome::Confirmed);
  EXPECT_FALSE(localizer_->wantsScan());
  EXPECT_EQ(localizer_->state(), LocalizationState::Tracking);
  // The confirmation hands out the accepted pose and every window scan's
  // stamp, the accepting scan last; the rows are written now.
  EXPECT_EQ((d.pose.matrix() - pose.matrix()).norm(), 0.0);
  ASSERT_EQ(d.window_stamps.size(), 3U);
  EXPECT_EQ(d.window_stamps[0], first);
  EXPECT_EQ(d.window_stamps[1], first + kScanPeriod);
  EXPECT_EQ(d.window_stamps[2], first + 2 * kScanPeriod);
  EXPECT_EQ(localizer_->acceptedAtNs(), d.window_stamps[2]);
  // The confirmed scan itself is not counted as tracked until onTracked(),
  // which is its row: it is not counted twice.
  EXPECT_FALSE(localizer_->lastScanTracked());
  EXPECT_EQ(localizer_->counters().tracked_scans, 0U);
  // The accepting window's stillness carries on: the gap is measured from its
  // last sample, so the scan after the acceptance sees no break.
  EXPECT_EQ(track(kGoodFit), TrackTransition::None);
  EXPECT_TRUE(localizer_->lastScanTracked());
  EXPECT_EQ(localizer_->counters().tracked_scans, 1U);
}

TEST_F(LocalizerTest, ADiscardedAcceptanceHandsOutNoRowsAtAll) {
  make();
  const auto accepted = accept();
  ASSERT_EQ(accepted.outcome, LocalizerOutcome::Accepted);
  EXPECT_TRUE(accepted.window_stamps.empty());
  const auto d = feed(gyroMoving(4));
  EXPECT_EQ(d.outcome, LocalizerOutcome::WindowRestarted);
  EXPECT_TRUE(d.acceptance_discarded);
  EXPECT_TRUE(d.window_stamps.empty());
  EXPECT_FALSE(localizer_->lastScanTracked());
  EXPECT_EQ(localizer_->counters().tracked_scans, 0U);
  // The pending stamps do not leak into the next acceptance.
  script_->results.push_back(acceptance(poseAt(1, 1, 1)));
  stillScan();
  stillScan();
  ASSERT_EQ(stillScan().outcome, LocalizerOutcome::Accepted);
  const auto confirmed = stillScan();
  ASSERT_EQ(confirmed.outcome, LocalizerOutcome::Confirmed);
  EXPECT_EQ(confirmed.window_stamps.size(), 3U);
}

TEST_F(LocalizerTest, MotionInTheFirstScanDiscardsTheAcceptance) {
  make();
  toTrackingPending();
  const auto d = feed(join(still(4), gyroMoving(3)));
  EXPECT_EQ(d.outcome, LocalizerOutcome::WindowRestarted);
  EXPECT_EQ(d.restart, WindowRestart::Motion);
  EXPECT_TRUE(d.acceptance_discarded);
  EXPECT_EQ(localizer_->state(), LocalizationState::Initializing);
  EXPECT_FALSE(localizer_->lastScanTracked());
  EXPECT_FALSE(localizer_->acceptedAtNs().has_value());
  EXPECT_FALSE(localizer_->lastGoodPose().has_value()); // the old one is back
  EXPECT_EQ(localizer_->counters().discarded_acceptances, 1U);
  EXPECT_EQ(localizer_->counters().restarts, 0U);
  // Not a failed attempt: the next window is attempt 1 again.
  EXPECT_EQ(localizer_->attempts(), 0U);
  // The new window starts after that scan.
  EXPECT_EQ(stillScan().window_scans, 1U);
  stillScan();
  const auto next = stillScan();
  EXPECT_EQ(next.outcome, LocalizerOutcome::Rejected);
  EXPECT_EQ(next.attempt, 1U);
  EXPECT_EQ(script_->calls.size(), 2U);
}

TEST_F(LocalizerTest, AGapOrNoSamplesInTheFirstScanDiscardsTheAcceptance) {
  make();
  toTrackingPending();
  imu_ns_ += 300 * kMs; // the alignment stalled the IMU stream
  auto d = stillScan();
  EXPECT_EQ(d.outcome, LocalizerOutcome::WindowRestarted);
  EXPECT_EQ(d.restart, WindowRestart::ImuGap);
  EXPECT_TRUE(d.acceptance_discarded);

  // And a scan with no sample at all.
  accept();
  d = feed({});
  EXPECT_EQ(d.restart, WindowRestart::NoImu);
  EXPECT_TRUE(d.acceptance_discarded);
  EXPECT_EQ(localizer_->state(), LocalizationState::Initializing);
}

TEST_F(LocalizerTest, ADiscardedAcceptanceLeavesNoPoseToFallBackOn) {
  make({hintAt(3.0, 4.0, 0.0, 1.2)});
  accept(poseAt(9, 9, 9));
  feed(gyroMoving(4)); // discarded
  EXPECT_FALSE(localizer_->lastGoodPose().has_value());
  // Every later window is rejected: WaitingForPose holds the prior, not the
  // pose that was thrown away.
  for (int i = 0; i < 9; ++i) {
    stillScan();
  }
  ASSERT_EQ(localizer_->state(), LocalizationState::WaitingForPose);
  EXPECT_EQ(localizer_->output().pose.translation(),
            Eigen::Vector3d(3.0, 4.0, 0.0));
}

TEST_F(LocalizerTest, TrackedBeforeTheFirstScanIsConfirmedIsAnError) {
  make();
  toTrackingPending();
  EXPECT_THROW(track(kGoodFit), std::logic_error);
}

TEST_F(LocalizerTest, ScansInTheWrongStateAreProgrammingErrors) {
  make();
  EXPECT_THROW(track(kGoodFit), std::logic_error); // Initializing
  toTracking();
  EXPECT_THROW(stillScan(), std::logic_error); // Tracking, confirmed
  localizer_->setPose(hintAt(0, 0, 0, 0));
  script_->results.push_back(rejection(AlignmentReason::SearchTooLarge));
  stillScan();
  stillScan();
  stillScan();
  EXPECT_THROW(track(kGoodFit), std::logic_error); // WaitingForPose
}

// --- Lost and recovery ---

TEST_F(LocalizerTest, LostNeedsLostScansConsecutiveBadScans) {
  make();
  toTracking();
  EXPECT_EQ(track(kBadFit), TrackTransition::None);
  EXPECT_EQ(track(kBadFit), TrackTransition::None); // N - 1
  EXPECT_EQ(localizer_->state(), LocalizationState::Tracking);
  EXPECT_EQ(track(kBadFit), TrackTransition::EnteredLost); // N
  EXPECT_EQ(localizer_->state(), LocalizationState::Lost);
  EXPECT_TRUE(localizer_->lastScanTracked()); // Lost rows are kept
}

TEST_F(LocalizerTest, AGoodScanResetsTheBadCount) {
  make();
  toTracking();
  track(kBadFit);
  track(kBadFit);
  track(kGoodFit);
  track(kBadFit);
  track(kBadFit);
  EXPECT_EQ(localizer_->state(), LocalizationState::Tracking);
  EXPECT_EQ(track(kBadFit), TrackTransition::EnteredLost);
}

TEST_F(LocalizerTest, TheLostGatesAreInclusiveOnTheGoodSide) {
  parameters_.lost_min_matched_fraction = 0.5;
  parameters_.lost_max_rms = 0.08;
  make();
  toTracking();
  // Exactly at a gate is not bad.
  for (int i = 0; i < 5; ++i) {
    track(fitOf(0.5, 0.08));
  }
  EXPECT_EQ(localizer_->state(), LocalizationState::Tracking);
  // One step beyond either gate is bad.
  track(fitOf(0.499, 0.01));
  track(fitOf(0.9, 0.0801));
  EXPECT_EQ(track(fitOf(0.499, 0.0801)), TrackTransition::EnteredLost);
}

TEST_F(LocalizerTest, AFitWithNoCorrespondencesIsBad) {
  make();
  toTracking();
  RegistrationFit none; // valid = false, zeros
  track(none);
  track(none);
  EXPECT_EQ(track(none), TrackTransition::EnteredLost);
}

TEST_F(LocalizerTest, RecoveryNeedsRecoverScansConsecutiveGoodScans) {
  make();
  toLost();
  EXPECT_EQ(track(kGoodFit), TrackTransition::None); // N - 1
  EXPECT_EQ(localizer_->state(), LocalizationState::Lost);
  EXPECT_EQ(track(kGoodFit), TrackTransition::Recovered); // N
  EXPECT_EQ(localizer_->state(), LocalizationState::Tracking);
  EXPECT_TRUE(localizer_->lastScanTracked());
  // The bad count starts again from zero.
  track(kBadFit);
  track(kBadFit);
  EXPECT_EQ(localizer_->state(), LocalizationState::Tracking);
}

TEST_F(LocalizerTest, AScanBetweenTheGatesKeepsLostAndResetsTheRecoverCount) {
  parameters_.lost_min_matched_fraction = 0.5;
  parameters_.lost_max_rms = 0.08;
  parameters_.recover_min_matched_fraction = 0.7;
  parameters_.recover_max_rms = 0.05;
  make();
  toLost();
  track(kGoodFit);
  // Not bad (so Tracking would not count it), not good enough to recover.
  track(fitOf(0.6, 0.06));
  track(kGoodFit);
  EXPECT_EQ(localizer_->state(), LocalizationState::Lost); // 1 since the reset
  EXPECT_EQ(track(kGoodFit), TrackTransition::Recovered);
}

TEST_F(LocalizerTest, TheRecoverGatesAreInclusive) {
  parameters_.recover_min_matched_fraction = 0.7;
  parameters_.recover_max_rms = 0.05;
  make();
  toLost();
  track(fitOf(0.7, 0.05));
  EXPECT_EQ(track(fitOf(0.7, 0.05)), TrackTransition::Recovered);
  for (int i = 0; i < 3; ++i) {
    track(kBadFit);
  }
  ASSERT_EQ(localizer_->state(), LocalizationState::Lost);
  track(fitOf(0.699, 0.01));
  track(fitOf(0.9, 0.0501));
  track(fitOf(0.699, 0.0501));
  EXPECT_EQ(localizer_->state(), LocalizationState::Lost);
}

TEST_F(LocalizerTest, LostTimesOutInTheStampsOfTheScans) {
  make();
  toTracking();
  const std::uint64_t entered = 100'000 * kMs;
  track(kBadFit, entered - 2 * kScanPeriod);
  track(kBadFit, entered - kScanPeriod);
  EXPECT_EQ(track(kBadFit, entered), TrackTransition::EnteredLost);

  // lost_timeout_s = 1: exactly one second after entering is not longer.
  EXPECT_EQ(track(kBadFit, entered + 1000 * kMs), TrackTransition::None);
  EXPECT_EQ(localizer_->state(), LocalizationState::Lost);
  EXPECT_EQ(track(kBadFit, entered + 1000 * kMs + 1),
            TrackTransition::TimedOut);
  EXPECT_EQ(localizer_->state(), LocalizationState::WaitingForPose);
  EXPECT_FALSE(localizer_->lastScanTracked());
  EXPECT_TRUE(localizer_->wantsScan()); // scans still arrive, to be ignored
}

TEST_F(LocalizerTest, ARecoveringScanWinsOverTheTimeout) {
  make();
  toLost();
  const std::uint64_t late = end_ns_ + 100'000 * kMs;
  track(kGoodFit);
  // The second good scan comes long after the timeout: recovery wins.
  EXPECT_EQ(track(kGoodFit, late), TrackTransition::Recovered);
  EXPECT_EQ(localizer_->state(), LocalizationState::Tracking);
}

TEST_F(LocalizerTest, TheTimeoutDoesNotLookAtTheWallClock) {
  make();
  toLost();
  // Many scans a few ms apart in stamps never time out, however long the test
  // runs.
  const std::uint64_t base = end_ns_;
  for (int i = 1; i <= 50; ++i) {
    EXPECT_EQ(track(kBadFit, base + static_cast<std::uint64_t>(i) * kMs),
              TrackTransition::None);
  }
  EXPECT_EQ(localizer_->state(), LocalizationState::Lost);
}

TEST_F(LocalizerTest, TheLastGoodPoseIsTheLastScanThatWasNotBad) {
  make();
  toTracking();
  const Eigen::Affine3d accepted = *localizer_->lastGoodPose();
  localizer_->onTracked(kBadFit, poseAt(7, 0, 0), end_ns_ += kScanPeriod);
  EXPECT_EQ(localizer_->lastGoodPose()->translation().x(),
            accepted.translation().x());
  localizer_->onTracked(kGoodFit, poseAt(8, 0, 0), end_ns_ += kScanPeriod);
  EXPECT_EQ(localizer_->lastGoodPose()->translation().x(), 8.0);
  localizer_->onTracked(kBadFit, poseAt(9, 0, 0), end_ns_ += kScanPeriod);
  EXPECT_EQ(localizer_->lastGoodPose()->translation().x(), 8.0);
}

TEST_F(LocalizerTest, TheLostCounters) {
  make();
  toLost();
  track(kBadFit);
  track(kBadFit); // 3 scans in Lost: the one that entered it and these
  track(kGoodFit);
  track(kGoodFit); // recovered
  for (int i = 0; i < 3; ++i) {
    track(kBadFit);
  }
  track(kGoodFit); // the second run: the entering scan and this one
  track(kGoodFit); // recovered
  const LocalizerCounters &c = localizer_->counters();
  EXPECT_EQ(c.lost_runs, 2U);
  EXPECT_EQ(c.longest_lost_run, 4U); // entered + 2 bad + 1 good (not enough)
  EXPECT_EQ(c.lost_scans, 4U + 2U);
  EXPECT_EQ(c.tracked_scans, 3U + 2U + 2U + 3U + 2U);
}

// --- WaitingForPose ---

TEST_F(LocalizerTest, WaitingForPoseIgnoresScansAndSamples) {
  make();
  toWaiting();
  const auto calls = script_->calls.size();
  const auto before = localizer_->output();
  for (int i = 0; i < 5; ++i) {
    const auto d = feed(gyroMoving(10));
    EXPECT_EQ(d.outcome, LocalizerOutcome::Ignored);
    EXPECT_FALSE(localizer_->lastScanTracked());
  }
  EXPECT_EQ(feed({}).outcome, LocalizerOutcome::Ignored);
  EXPECT_EQ(localizer_->state(), LocalizationState::WaitingForPose);
  EXPECT_EQ(script_->calls.size(), calls);
  EXPECT_EQ((localizer_->output().pose.matrix() - before.pose.matrix()).norm(),
            0.0);
  EXPECT_EQ(localizer_->counters().restarts, 0U);
}

// --- setPose and reset ---

namespace states {
enum Where { Initializing, Collecting, Pending, Tracking, Lost, Waiting };
}

class LocalizerFromEveryState
    : public LocalizerTest,
      public ::testing::WithParamInterface<states::Where> {
protected:
  void goTo(states::Where where) {
    make({hintAt(1, 0, 0, 0), hintAt(2, 0, 0, 0)});
    switch (where) {
    case states::Initializing:
      break;
    case states::Collecting:
      stillScan();
      stillScan();
      break;
    case states::Pending:
      script_->results.push_back(rejection(AlignmentReason::HighRms));
      script_->results.push_back(acceptance(poseAt(5, 6, 1)));
      stillScan();
      stillScan();
      ASSERT_EQ(stillScan().outcome, LocalizerOutcome::Accepted);
      break;
    case states::Tracking:
      toTracking();
      break;
    case states::Lost:
      toLost();
      break;
    case states::Waiting:
      toWaiting();
      break;
    }
  }
};

TEST_P(LocalizerFromEveryState, SetPoseStartsAFreshWindowWithTheNewHint) {
  goTo(GetParam());
  const LocalizerCounters before = localizer_->counters();
  script_->calls.clear();
  localizer_->setPose(hintAt(10, 11, 12, 1.0, 0.3, 0.2));
  localizer_->setPose(hintAt(20, 21, 22, 2.0, 0.6, 0.4)); // the latest wins

  EXPECT_EQ(localizer_->state(), LocalizationState::Initializing);
  EXPECT_TRUE(localizer_->wantsScan());
  EXPECT_FALSE(localizer_->lastScanTracked());
  EXPECT_EQ(localizer_->attempts(), 0U);
  EXPECT_FALSE(localizer_->lastGoodPose().has_value()); // cleared
  ASSERT_EQ(localizer_->hints().size(), 1U);
  EXPECT_EQ(localizer_->hints()[0].pose.x, 20.0);
  EXPECT_EQ(localizer_->counters().accepted, before.accepted); // kept
  // The prior sits at the new hint.
  EXPECT_EQ(localizer_->output().pose.translation().x(), 20.0);

  // A fresh window: it takes init_scans scans of its own.
  EXPECT_EQ(stillScan().window_scans, 1U);
  stillScan();
  const auto d = stillScan();
  EXPECT_EQ(d.attempt, 1U);
  ASSERT_EQ(script_->calls.size(), 1U);
  EXPECT_EQ(script_->calls[0].window_points, 3 * kScanPoints);
  EXPECT_EQ(script_->calls[0].hint.pose.x, 20.0);
  EXPECT_EQ(script_->calls[0].hint.pose.y, 21.0);
  EXPECT_EQ(script_->calls[0].hint.position_sigma, 0.6);
  EXPECT_EQ(script_->calls[0].hint.heading_sigma, 0.4);
}

TEST_P(LocalizerFromEveryState, AnInvalidHintIsRefusedAndNothingChanges) {
  goTo(GetParam());
  const LocalizationState state = localizer_->state();
  const bool wants = localizer_->wantsScan();
  const std::size_t hints = localizer_->hints().size();
  const unsigned attempts = localizer_->attempts();
  for (const AlignmentHint &bad :
       {hintAt(std::nan(""), 0, 0, 0), hintAt(0, 0, INFINITY, 0),
        hintAt(0, 0, 0, std::nan("")), hintAt(0, 0, 0, 0, -1.0, 0.1),
        hintAt(0, 0, 0, 0, 0.1, -1.0)}) {
    EXPECT_THROW(localizer_->setPose(bad), std::invalid_argument);
  }
  EXPECT_EQ(localizer_->state(), state);
  EXPECT_EQ(localizer_->wantsScan(), wants);
  EXPECT_EQ(localizer_->hints().size(), hints);
  EXPECT_EQ(localizer_->attempts(), attempts);
}

TEST_P(LocalizerFromEveryState, ResetReturnsToTheStartHintsAndKeepsTheMap) {
  goTo(GetParam());
  const void *map = &localizer_->map().map();
  const std::size_t points = localizer_->map().statistics().points_kept;
  const std::size_t windows = localizer_->counters().windows_aligned;
  localizer_->setPose(hintAt(30, 0, 0, 0));
  script_->calls.clear();
  localizer_->reset();

  EXPECT_EQ(localizer_->state(), LocalizationState::Initializing);
  EXPECT_FALSE(localizer_->lastScanTracked());
  EXPECT_EQ(localizer_->attempts(), 0U);
  EXPECT_FALSE(localizer_->lastGoodPose().has_value()); // cleared
  ASSERT_EQ(localizer_->hints().size(), 2U);
  EXPECT_EQ(localizer_->hints()[0].pose.x, 1.0);
  EXPECT_EQ(localizer_->hints()[1].pose.x, 2.0);
  EXPECT_EQ(&localizer_->map().map(), map);
  EXPECT_EQ(localizer_->map().statistics().points_kept, points);
  EXPECT_GE(localizer_->counters().windows_aligned, windows);

  EXPECT_EQ(stillScan().window_scans, 1U); // the window is empty
  stillScan();
  stillScan();
  ASSERT_EQ(script_->calls.size(), 2U); // both start hints, in order
  EXPECT_EQ(script_->calls[0].hint.pose.x, 1.0);
  EXPECT_EQ(script_->calls[1].hint.pose.x, 2.0);
}

TEST_P(LocalizerFromEveryState, TheScanAfterASetPoseIsNotTheOldFirstScan) {
  goTo(GetParam());
  localizer_->setPose(hintAt(0, 0, 0, 0));
  // Even after Pending, a moving scan is a window restart, not a discarded
  // acceptance.
  const auto d = feed(gyroMoving(4));
  EXPECT_EQ(d.outcome, LocalizerOutcome::WindowRestarted);
  EXPECT_FALSE(d.acceptance_discarded);
}

INSTANTIATE_TEST_SUITE_P(States, LocalizerFromEveryState,
                         ::testing::Values(states::Initializing,
                                           states::Collecting, states::Pending,
                                           states::Tracking, states::Lost,
                                           states::Waiting));

// --- lastScanTracked ---

TEST_F(LocalizerTest, LastScanTrackedInEachState) {
  make();
  EXPECT_FALSE(localizer_->lastScanTracked());
  stillScan();
  EXPECT_FALSE(localizer_->lastScanTracked()); // a window scan
  stillScan();
  const auto accepted = [&] {
    script_->results.push_back(acceptance(poseAt(1, 1, 1)));
    return stillScan();
  }();
  EXPECT_EQ(accepted.outcome, LocalizerOutcome::Accepted);
  EXPECT_FALSE(
      localizer_->lastScanTracked()); // the accepting scan: provisional

  EXPECT_EQ(stillScan().outcome, LocalizerOutcome::Confirmed);
  EXPECT_FALSE(localizer_->lastScanTracked()); // its row comes from onTracked()
  track(kGoodFit);
  EXPECT_TRUE(localizer_->lastScanTracked());
  for (int i = 0; i < 3; ++i) {
    track(kBadFit);
  }
  EXPECT_TRUE(localizer_->lastScanTracked()); // Lost

  localizer_->reset();
  EXPECT_FALSE(localizer_->lastScanTracked());
  stillScan();
  stillScan();
  EXPECT_FALSE(stillScan().outcome == LocalizerOutcome::Accepted);
  EXPECT_FALSE(localizer_->lastScanTracked()); // a rejected window's scan
}

// --- the output ---

TEST_F(LocalizerTest, TheOutputBeforeAnySampleIsLevelAtTheHint) {
  make({hintAt(1.0, 2.0, 0.5, 0.7)});
  const auto out = localizer_->output();
  EXPECT_EQ(out.state, LocalizationState::Initializing);
  EXPECT_FALSE(out.lost);
  EXPECT_FALSE(out.per_imu_sample);
  EXPECT_EQ(out.pose.translation(), Eigen::Vector3d(1.0, 2.0, 0.5));
  const Eigen::Matrix3d level =
      Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  EXPECT_LT((out.pose.linear() - level).norm(), 1e-12);
}

TEST_F(LocalizerTest, ThePriorIsTiltedByTheMeanSpecificForce) {
  make({hintAt(1.0, 2.0, 0.5, 0.7)});
  // About 6 degrees of roll and 4 of pitch.
  const Eigen::Vector3d force(-0.07, 0.1, 0.99);
  Samples imu;
  for (int i = 0; i < 6; ++i) {
    imu_ns_ += kSamplePeriod;
    imu.push_back(sampleAt(imu_ns_, 0.0F, static_cast<float>(force.z()),
                           static_cast<float>(force.x())));
    imu.back().ay = static_cast<float>(force.y());
  }
  // The deviation from g must stay below the threshold for the samples to be
  // still: |force| * g is 9.77 m/s^2, within 0.5 of g.
  ASSERT_EQ(feed(imu).outcome, LocalizerOutcome::Collecting);

  const auto out = localizer_->output();
  EXPECT_EQ(out.pose.translation(), Eigen::Vector3d(1.0, 2.0, 0.5));
  const Eigen::Vector3d up_in_body =
      out.pose.linear().transpose() * Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d expected = force.normalized();
  EXPECT_LT((up_in_body - expected).norm(), 1e-6);
  EXPECT_NEAR(headingOf(out.pose.linear()), 0.7, 1e-9);
  // The same function the aligner's candidates use.
  const auto reference = rotationFromHeadingAndGravity(0.7, force);
  ASSERT_TRUE(reference.has_value());
  EXPECT_LT((out.pose.linear() - *reference).norm(), 1e-6);
}

TEST_F(LocalizerTest, ThePriorIsLevelAgainWhenTheWindowRestarts) {
  make();
  feed(join(still(4), samples(3, 0.0F, 1.0F, 0.1F)));
  EXPECT_GT(
      (localizer_->output().pose.linear() -
       Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()).toRotationMatrix())
          .norm(),
      1e-3);
  feed(gyroMoving(5));
  EXPECT_LT(
      (localizer_->output().pose.linear() -
       Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()).toRotationMatrix())
          .norm(),
      1e-12);
}

TEST_F(LocalizerTest, ALevelPriorWhenTheForceGivesNoOrientation) {
  make();
  // The body's x axis along gravity: the helper refuses, the prior is level.
  // (The samples are still enough only if the norm is g.)
  Samples imu;
  for (int i = 0; i < 4; ++i) {
    imu_ns_ += kSamplePeriod;
    imu.push_back(sampleAt(imu_ns_, 0.0F, 0.0F, 1.0F));
  }
  ASSERT_EQ(feed(imu).outcome, LocalizerOutcome::Collecting);
  const Eigen::Matrix3d level =
      Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  EXPECT_LT((localizer_->output().pose.linear() - level).norm(), 1e-12);
}

TEST_F(LocalizerTest, TheOutputInTrackingAndLostIsTheEstimate) {
  make();
  toTrackingPending();
  auto out =
      localizer_->output(); // before the first tracked scan: the accepted
  EXPECT_EQ(out.state, LocalizationState::Tracking);
  EXPECT_TRUE(out.per_imu_sample);
  EXPECT_FALSE(out.lost);
  EXPECT_EQ(out.pose.translation(), Eigen::Vector3d(5, 6, 1));

  stillScan();
  localizer_->onTracked(kGoodFit, poseAt(5.2, 6.1, 1.0), end_ns_ + 1);
  out = localizer_->output();
  EXPECT_EQ(out.pose.translation(), Eigen::Vector3d(5.2, 6.1, 1.0));
  EXPECT_TRUE(out.per_imu_sample);

  for (int i = 0; i < 3; ++i) {
    localizer_->onTracked(kBadFit, poseAt(5.3 + i, 6.1, 1.0), end_ns_ + 2 + i);
  }
  out = localizer_->output();
  EXPECT_EQ(out.state, LocalizationState::Lost);
  EXPECT_TRUE(out.lost);
  EXPECT_TRUE(out.per_imu_sample);
  EXPECT_NEAR(out.pose.translation().x(), 7.3, 1e-12);
  EXPECT_EQ(out.pose.translation().y(), 6.1);
}

TEST_F(LocalizerTest, WaitingForPoseHoldsTheLastGoodPose) {
  make();
  toTracking();
  localizer_->onTracked(kGoodFit, poseAt(8, 0, 0), end_ns_ + 1);
  localizer_->onTracked(kBadFit, poseAt(9, 0, 0), end_ns_ + 2);
  for (int i = 0; i < 2; ++i) {
    localizer_->onTracked(kBadFit, poseAt(10, 0, 0), end_ns_ + 3 + i);
  }
  ASSERT_EQ(localizer_->state(), LocalizationState::Lost);
  localizer_->onTracked(kBadFit, poseAt(11, 0, 0), end_ns_ + 2'000'000'000ULL);
  ASSERT_EQ(localizer_->state(), LocalizationState::WaitingForPose);
  auto out = localizer_->output();
  EXPECT_EQ(out.state, LocalizationState::WaitingForPose);
  EXPECT_FALSE(out.per_imu_sample);
  EXPECT_FALSE(out.lost);
  EXPECT_EQ(out.pose.translation().x(), 8.0); // not the lost estimates
  feed(still(5));
  EXPECT_EQ(localizer_->output().pose.translation().x(), 8.0); // frozen
}

TEST_F(LocalizerTest, AfterSetPoseWaitingForPoseShowsTheNewPriorNotTheOldPose) {
  make({hintAt(1.0, 2.0, 0.5, 0.0)});
  toTracking();
  localizer_->onTracked(kGoodFit, poseAt(8, 0, 0), end_ns_ + 1);
  ASSERT_TRUE(localizer_->lastGoodPose().has_value());

  // The operator says the sensor is far away; every window is rejected.
  localizer_->setPose(hintAt(40.0, -30.0, 2.0, 1.0));
  for (int i = 0; i < 9; ++i) {
    stillScan();
  }
  ASSERT_EQ(localizer_->state(), LocalizationState::WaitingForPose);
  const auto out = localizer_->output();
  EXPECT_EQ(out.pose.translation(), Eigen::Vector3d(40.0, -30.0, 2.0));
  EXPECT_NEAR(headingOf(out.pose.linear()), 1.0, 1e-9);
  EXPECT_FALSE(localizer_->lastGoodPose().has_value());
}

TEST_F(LocalizerTest, AfterResetWaitingForPoseShowsThePriorNotTheOldPose) {
  make({hintAt(1.0, 2.0, 0.5, 0.0)});
  toTracking();
  localizer_->onTracked(kGoodFit, poseAt(8, 0, 0), end_ns_ + 1);
  localizer_->reset();
  for (int i = 0; i < 9; ++i) {
    stillScan();
  }
  ASSERT_EQ(localizer_->state(), LocalizationState::WaitingForPose);
  EXPECT_EQ(localizer_->output().pose.translation(),
            Eigen::Vector3d(1.0, 2.0, 0.5));
}

TEST_F(LocalizerTest, WaitingForPoseWithoutAGoodPoseHoldsTheLastPrior) {
  make({hintAt(3.0, 4.0, 0.0, 1.2)});
  toWaiting();
  const auto out = localizer_->output();
  EXPECT_EQ(out.state, LocalizationState::WaitingForPose);
  EXPECT_EQ(out.pose.translation(), Eigen::Vector3d(3.0, 4.0, 0.0));
  // The prior of the last window: tilted by its force (still level here).
  EXPECT_NEAR(headingOf(out.pose.linear()), 1.2, 1e-9);
  const Eigen::Affine3d frozen = out.pose;
  feed(still(5));
  EXPECT_EQ((localizer_->output().pose.matrix() - frozen.matrix()).norm(), 0.0);
}

TEST_F(LocalizerTest, TheOutputInInitializingIsConstantAcrossScans) {
  make();
  stillScan();
  const Eigen::Affine3d first = localizer_->output().pose;
  stillScan();
  EXPECT_EQ((localizer_->output().pose.matrix() - first.matrix()).norm(), 0.0);
  EXPECT_FALSE(localizer_->output().per_imu_sample);
}

// --- determinism ---

TEST(LocalizerNames, AreStable) {
  EXPECT_EQ(toString(LocalizationState::Initializing), "initializing");
  EXPECT_EQ(toString(LocalizationState::Tracking), "tracking");
  EXPECT_EQ(toString(LocalizationState::Lost), "lost");
  EXPECT_EQ(toString(LocalizationState::WaitingForPose), "waiting_for_pose");
  EXPECT_EQ(toString(WindowRestart::Motion), "motion");
  EXPECT_EQ(toString(WindowRestart::ImuGap), "imu_gap");
  EXPECT_EQ(toString(WindowRestart::NoImu), "no_imu");
  EXPECT_EQ(toString(TrackTransition::TimedOut), "timed_out");
  EXPECT_EQ(toString(LocalizerOutcome::GaveUp), "gave_up");
}

// --- the real aligner behind the interface ---

struct Patch {
  Eigen::Vector3d origin, u, v;
};

void addBox(std::vector<Patch> &patches, const Eigen::Vector3d &low,
            const Eigen::Vector3d &high) {
  const Eigen::Vector3d d = high - low;
  const Eigen::Vector3d x(d.x(), 0, 0), y(0, d.y(), 0), z(0, 0, d.z());
  patches.push_back({low, x, y});
  patches.push_back({low + z, x, y});
  patches.push_back({low, x, z});
  patches.push_back({low + y, x, z});
  patches.push_back({low, y, z});
  patches.push_back({low + x, y, z});
}

// The asymmetric room of test_initial_aligner.cc.
std::vector<Patch> asymmetricRoom() {
  std::vector<Patch> patches;
  addBox(patches, {0, 0, 0}, {6.0, 4.0, 2.5});
  addBox(patches, {4.2, 0.4, 0.0}, {5.4, 1.6, 1.4});
  addBox(patches, {0.0, 2.6, 0.8}, {0.5, 3.8, 1.2});
  return patches;
}

std::vector<Eigen::Vector3d> sample(const std::vector<Patch> &patches,
                                    double density, unsigned seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  std::vector<Eigen::Vector3d> points;
  for (const Patch &patch : patches) {
    const double area = patch.u.cross(patch.v).norm();
    const auto count = static_cast<std::size_t>(area * density);
    for (std::size_t i = 0; i < count; ++i) {
      points.push_back(patch.origin + unit(rng) * patch.u +
                       unit(rng) * patch.v);
    }
  }
  return points;
}

PointCloud toCloud(const std::vector<Eigen::Vector3d> &points) {
  PointCloud cloud;
  for (const auto &p : points) {
    cloud.emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()),
                       static_cast<float>(p.z()), 100.0F);
  }
  return cloud;
}

TEST(LocalizerWithTheRealAligner, AcceptsTwoStillScansOfARoom) {
  const std::vector<Patch> room = asymmetricRoom();
  LocalizationMapParameters map_parameters;
  map_parameters.voxel_size = 0.1F;
  map_parameters.max_points_per_voxel = 5;
  map_parameters.search_radius = 1;
  map_parameters.coarse = CoarseMapParameters{0.25F, 8, 4};
  LocalizationMap map = LocalizationMap::forStartup(
      {std::make_shared<const PointCloud>(toCloud(sample(room, 250.0, 1)))},
      map_parameters);

  LocalizationParameters parameters;
  parameters.init_scans = 2;
  const Eigen::Affine3d truth = poseAt(1.8, 2.3, 1.2, 0.3);
  std::unique_ptr<IInitialAligner> aligner = std::make_unique<InitialAligner>(
      InitialAlignerParameters::fromLocalization(parameters), silentLogger(),
      1);
  Localizer localizer(std::move(map), std::move(aligner), parameters,
                      {hintAt(2.0, 2.1, 1.2, 0.2)}, kGravity, silentLogger());

  // Two windows' halves: the room seen from the truth, two samplings.
  const Eigen::Affine3d inverse = truth.inverse();
  const Eigen::Vector3d up_in_body =
      truth.linear().transpose() * Eigen::Vector3d::UnitZ();
  std::uint64_t imu_ns = 0, end_ns = 0;
  LocalizerDecision decision;
  for (unsigned seed : {7U, 8U}) {
    std::vector<Eigen::Vector3d> points = sample(room, 35.0, seed);
    for (auto &p : points) {
      p = inverse * p;
    }
    Samples imu;
    for (int i = 0; i < 8; ++i) {
      imu_ns += 5 * kMs;
      msensor::IMUData s{};
      s.header.timestamp = imu_ns;
      s.ax = static_cast<float>(up_in_body.x());
      s.ay = static_cast<float>(up_in_body.y());
      s.az = static_cast<float>(up_in_body.z());
      imu.push_back(s);
    }
    end_ns += 50 * kMs;
    decision = localizer.onScan(imu, toCloud(points), end_ns);
  }
  ASSERT_EQ(decision.outcome, LocalizerOutcome::Accepted)
      << toString(decision.reason);
  EXPECT_LT((decision.pose.translation() - truth.translation()).norm(), 0.02);
  EXPECT_EQ(localizer.state(), LocalizationState::Tracking);
  EXPECT_FALSE(localizer.lastScanTracked()); // provisional until confirmed
  ASSERT_TRUE(localizer.lastAlignment().has_value());
  EXPECT_TRUE(localizer.lastAlignment()->accepted());
}

} // namespace
