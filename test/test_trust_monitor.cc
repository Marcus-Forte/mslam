// TrustMonitor: the 3-of-5 flag and its two log lines, reset() and the run
// summary.

#include "mslam/slam/TrustMonitor.hh"

#include <gtest/gtest.h>
#include <limits>
#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>
#include <sstream>

namespace {

constexpr double kInfinity = std::numeric_limits<double>::infinity();

/// A monitor whose log lines ("level message") are kept.
struct Monitored {
  std::ostringstream log;
  std::shared_ptr<spdlog::logger> logger = [this] {
    auto sink = std::make_shared<spdlog::sinks::ostream_sink_st>(log);
    sink->set_pattern("%l %v");
    auto out = std::make_shared<spdlog::logger>("trust", sink);
    out->set_level(spdlog::level::info);
    return out;
  }();
  mslam::TrustMonitor monitor{logger};
  std::size_t scan = 0;

  mslam::PoseTrust add(const mslam::ScanTrust &trust) {
    ++scan;
    return monitor.add(scan, static_cast<std::int64_t>(1000 * scan), trust);
  }
  /// The log so far, emptied.
  std::string take() {
    std::string out = log.str();
    log.str("");
    return out;
  }
};

mslam::ScanTrust good(double position_m = 0.001, double rotation_rad = 0.0002) {
  return {.position_sigma_m = position_m,
          .rotation_sigma_rad = rotation_rad,
          .translation_information = 0.2,
          .rotation_information = 1.5,
          .noise_estimated = true};
}

mslam::ScanTrust poor() {
  mslam::ScanTrust trust = good(kInfinity, 0.0002);
  trust.translation_information = 0.01;
  return trust;
}

TEST(TrustMonitor, FlagsThreePoorScansOfFiveAndClearsWithNone) {
  Monitored m;
  EXPECT_FALSE(m.add(good()).poorly_constrained);
  EXPECT_FALSE(m.add(poor()).poorly_constrained);
  EXPECT_FALSE(m.add(poor()).poorly_constrained);
  EXPECT_FALSE(m.add(good()).poorly_constrained);
  EXPECT_EQ(m.take(), "");
  const mslam::PoseTrust flagged = m.add(poor());
  EXPECT_TRUE(flagged.poorly_constrained);
  EXPECT_EQ(flagged.position_sigma_m, kInfinity);
  EXPECT_EQ(flagged.rotation_sigma_rad, 0.0002);
  EXPECT_EQ(m.take(),
            "warning Poorly constrained: 3 of the last 5 scans see too little "
            "structure to fix the pose in every direction (at scan 5 @ 5000: "
            "translation 0.0100, gate 0.03; rotation 1.5000 m^2, gate 0.1)\n");

  // Steady while any of the last five is poor, and said once.
  for (int i = 0; i < 4; ++i) {
    EXPECT_TRUE(m.add(good()).poorly_constrained) << i;
  }
  EXPECT_EQ(m.take(), "");
  EXPECT_FALSE(m.add(good()).poorly_constrained);
  EXPECT_EQ(m.take(), "info Well constrained again at scan 10 @ 10000\n");

  // Two of five never flag.
  for (int i = 0; i < 4; ++i) {
    m.add(poor());
    m.add(poor());
    m.add(good());
    m.add(good());
    m.add(good());
  }
  EXPECT_EQ(m.take(), "");
}

// Either gate counts, and so does a scan with no noise estimate, whatever the
// gates are.
TEST(TrustMonitor, TooLittleStructureIsEitherGateOrNoNoiseEstimate) {
  mslam::ScanTrust rotation = good();
  rotation.rotation_information = 0.05;
  for (const mslam::ScanTrust &trust : {rotation, mslam::ScanTrust{}}) {
    Monitored m;
    m.add(trust);
    m.add(trust);
    EXPECT_TRUE(m.add(trust).poorly_constrained);
  }
  Monitored m;
  mslam::TrustMonitor open(m.logger, {.translation = 0.0, .rotation = 0.0});
  open.add(1, 0, mslam::ScanTrust{});
  open.add(2, 0, mslam::ScanTrust{});
  EXPECT_TRUE(open.add(3, 0, mslam::ScanTrust{}).poorly_constrained);
}

TEST(TrustMonitor, ResetClearsTheFlagAndKeepsTheCounters) {
  Monitored m;
  for (int i = 0; i < 3; ++i) {
    m.add(poor());
  }
  EXPECT_TRUE(m.monitor.poorlyConstrained());
  m.monitor.reset();
  EXPECT_FALSE(m.monitor.poorlyConstrained());
  // The recent scans are forgotten: two more poor ones are not enough.
  EXPECT_FALSE(m.add(poor()).poorly_constrained);
  EXPECT_FALSE(m.add(poor()).poorly_constrained);
  EXPECT_NE(m.monitor.summary().find("n=5 |"), std::string::npos);
  EXPECT_NE(m.monitor.summary().find("too little structure: 5"),
            std::string::npos);
}

TEST(TrustMonitor, SummarizesMeansOfTheFiniteValuesAndMaximaOfAll) {
  Monitored m;
  EXPECT_EQ(m.monitor.summary(),
            "n=0 | position sigma mean/max 0.000/0.000 mm | rotation sigma "
            "mean/max 0.000/0.000 mrad | scans with too little structure: 0");
  m.add(good(0.001, 0.0002));
  m.add(good(0.003, 0.0006));
  EXPECT_EQ(m.monitor.summary(),
            "n=2 | position sigma mean/max 2.000/3.000 mm | rotation sigma "
            "mean/max 0.400/0.600 mrad | scans with too little structure: 0");
  m.add(poor());
  EXPECT_EQ(m.monitor.summary(),
            "n=3 | position sigma mean/max 2.000/inf mm | rotation sigma "
            "mean/max 0.333/0.600 mrad | scans with too little structure: 1");

  Monitored none;
  none.add(mslam::ScanTrust{});
  EXPECT_EQ(none.monitor.summary(),
            "n=1 | position sigma mean/max inf/inf mm | rotation sigma "
            "mean/max inf/inf mrad | scans with too little structure: 1");
}

TEST(TrustMonitor, LogsEveryScanAtDebug) {
  Monitored m;
  m.logger->set_level(spdlog::level::debug);
  m.add(good(0.0012345, 0.0006789));
  EXPECT_EQ(m.take(), "debug Trust scan 1 @ 1000: position 1.234 mm, rotation "
                      "0.679 mrad, structure 0.2000 / 1.5000 m^2\n");
}

} // namespace
