#include "mslam/slam/ScanTrajectory.hh"
#include "mslam/slam/TumTrajectory.hh"

#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using mslam::ScanRecord;
using mslam::StampedPose;

Eigen::Affine3d pose(double x, double y, double z, double yaw,
                     double pitch = 0.0, double roll = 0.0) {
  Eigen::Affine3d T = Eigen::Affine3d::Identity();
  T.linear() = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
                   .toRotationMatrix();
  T.translation() = Eigen::Vector3d(x, y, z);
  return T;
}

double maxDifference(const Eigen::Affine3d &a, const Eigen::Affine3d &b) {
  return (a.matrix() - b.matrix()).cwiseAbs().maxCoeff();
}

ScanRecord record(std::int64_t stamp_ns, const Eigen::Affine3d &T,
                  std::int64_t keyframe_id, bool seed = false) {
  ScanRecord r;
  r.stamp_ns = stamp_ns;
  r.T_odom_scan = T;
  r.keyframe_id = keyframe_id;
  r.seed = seed;
  return r;
}

// ---------------------------------------------------------------------------
// resolveTrajectory

// Two keyframes: 0 is the gauge, 1 was opened at an odom pose and then moved
// by an optimization to poses[1].
struct TwoKeyframes {
  TwoKeyframes() {
    result.poses = {Eigen::Affine3d::Identity(), pose(1.5, 0.2, -0.1, 0.15)};
    result.poses_odom = {Eigen::Affine3d::Identity(), pose(1.0, 0.0, 0.0, 0.1)};
    result.T_map_odom =
        result.poses[1] * mslam::inverseRigid(result.poses_odom[1]);
    correction = result.T_map_odom;
  }
  mslam::PoseGraphResult result;
  Eigen::Affine3d correction;
};

TEST(ResolveTrajectory, AppliesTheCorrectionOfTheKeyframeOfEachScan) {
  const TwoKeyframes graph;
  const Eigen::Affine3d a = pose(0.2, 0.0, 0.0, 0.01);
  const Eigen::Affine3d b = pose(1.3, 0.1, 0.0, 0.12);
  const std::vector<ScanRecord> records = {
      record(100, Eigen::Affine3d::Identity(), 0, true), record(200, a, 0),
      record(300, graph.result.poses_odom[1], 1), record(400, b, 1)};

  const auto rows = mslam::resolveTrajectory(records, &graph.result);

  ASSERT_EQ(rows.size(), records.size());
  for (std::size_t i = 0; i < rows.size(); ++i) {
    EXPECT_EQ(rows[i].stamp_ns, records[i].stamp_ns);
  }
  // Keyframe 0 is the gauge: its scans stay where the odometry put them.
  EXPECT_LT(maxDifference(rows[0].pose, Eigen::Affine3d::Identity()), 1e-15);
  EXPECT_LT(maxDifference(rows[1].pose, a), 1e-15);
  // The scan that opened keyframe 1 lands on the keyframe's optimized pose.
  EXPECT_LT(maxDifference(rows[2].pose, graph.result.poses[1]), 1e-12);
  // The next one carries the keyframe's correction, bit for bit.
  EXPECT_EQ(rows[3].pose.matrix(), (graph.correction * b).matrix());
  // So its relative motion to the opening scan is the odometry's.
  EXPECT_LT(maxDifference(mslam::inverseRigid(rows[2].pose) * rows[3].pose,
                          mslam::inverseRigid(graph.result.poses_odom[1]) * b),
            1e-12);
}

TEST(ResolveTrajectory, ANullResultGivesTheOdomPosesUnchanged) {
  const std::vector<ScanRecord> records = {
      record(1, pose(0, 0, 0, 0), -1, true),
      record(2, pose(0.1, 0.2, 0.3, 0.4), -1),
      record(3, pose(0.5, 0.2, 0.3, 0.5), 7)};
  const auto rows = mslam::resolveTrajectory(records, nullptr);
  ASSERT_EQ(rows.size(), 3U);
  for (std::size_t i = 0; i < rows.size(); ++i) {
    EXPECT_EQ(rows[i].pose.matrix(), records[i].T_odom_scan.matrix());
    EXPECT_EQ(rows[i].stamp_ns, records[i].stamp_ns);
  }
  EXPECT_TRUE(
      mslam::resolveTrajectory(std::vector<ScanRecord>{}, nullptr).empty());
}

TEST(ResolveTrajectory, ARecordWithoutAKeyframeKeepsItsOdomPoseWithAResult) {
  const TwoKeyframes graph;
  const std::vector<ScanRecord> records = {
      record(1, pose(0.1, 0.2, 0.3, 0.4), -1)};
  const auto rows = mslam::resolveTrajectory(records, &graph.result);
  EXPECT_EQ(rows[0].pose.matrix(), records[0].T_odom_scan.matrix());
}

TEST(ResolveTrajectory, AKeyframeNotInTheResultYetUsesTheLatestCorrection) {
  const TwoKeyframes graph; // keyframes 0 and 1 only
  const Eigen::Affine3d open = pose(2.0, 0.5, 0.0, 0.3);
  const std::vector<ScanRecord> records = {record(1, open, 2),
                                           record(2, open, 9)};
  const auto rows = mslam::resolveTrajectory(records, &graph.result);
  for (const auto &row : rows) {
    EXPECT_EQ(row.pose.matrix(), (graph.result.T_map_odom * open).matrix());
  }
}

TEST(ResolveTrajectory, AnEmptyResultFallsBackToItsIdentityCorrection) {
  const mslam::PoseGraphResult empty; // no keyframe yet, T_map_odom = identity
  const Eigen::Affine3d T = pose(0.1, 0.2, 0.3, 0.4);
  const std::vector<ScanRecord> records = {record(5, T, 0)};
  const auto rows = mslam::resolveTrajectory(records, &empty);
  EXPECT_EQ(rows[0].pose.matrix(), T.matrix());
}

// ---------------------------------------------------------------------------
// TUM writer and reader

std::string write(const std::vector<StampedPose> &rows,
                  const mslam::TumExportInfo &info = {}) {
  std::ostringstream out;
  mslam::writeTumTrajectory(out, info, rows);
  return out.str();
}

std::vector<StampedPose> read(const std::string &text) {
  std::istringstream in(text);
  return mslam::readTumTrajectory(in, "test.tum");
}

std::string errorOf(const std::string &text) {
  try {
    read(text);
  } catch (const std::runtime_error &error) {
    return error.what();
  }
  return {};
}

std::vector<std::string> dataLines(const std::string &text) {
  std::vector<std::string> lines;
  std::istringstream in(text);
  for (std::string line; std::getline(in, line);) {
    if (!line.empty() && line.front() != '#') {
      lines.push_back(line);
    }
  }
  return lines;
}

TEST(TumTrajectory, RoundTripsStampsExactlyAndPosesToNineDecimals) {
  const std::vector<StampedPose> rows = {
      {1'764'000'000'123'456'789, pose(1.25, -2.5, 0.125, 0.3, -0.2, 0.1)},
      {1'764'000'000'223'456'789, pose(-100.123456789, 5.0, -0.000000001, 3.0)},
      {1'764'000'001'000'000'000, pose(0, 0, 0, 0)}};
  const auto back = read(write(rows));
  ASSERT_EQ(back.size(), rows.size());
  for (std::size_t i = 0; i < rows.size(); ++i) {
    EXPECT_EQ(back[i].stamp_ns, rows[i].stamp_ns);
    EXPECT_LT(maxDifference(back[i].pose, rows[i].pose), 2e-9) << i;
  }
}

TEST(TumTrajectory, FormatsTheStampFromIntegerNanoseconds) {
  // 1764000000.123456789 has no exact double representation: the text must
  // still carry every digit.
  const std::string text = write({{1'764'000'000'123'456'789, pose(0, 0, 0, 0)},
                                  {1'764'000'000'123'456'790, pose(0, 0, 0, 0)},
                                  {5, pose(0, 0, 0, 0)}});
  const auto lines = dataLines(text);
  ASSERT_EQ(lines.size(), 3U);
  EXPECT_EQ(lines[0].substr(0, lines[0].find(' ')), "1764000000.123456789");
  EXPECT_EQ(lines[1].substr(0, lines[1].find(' ')), "1764000000.123456790");
  EXPECT_EQ(lines[2].substr(0, lines[2].find(' ')), "0.000000005");
  // (A non-increasing file is still written, with a warning.)
  EXPECT_NE(text.find("# WARNING: 1 stamps"), std::string::npos);
}

TEST(TumTrajectory, ReadsTheStampWithoutGoingThroughADouble) {
  const std::string pose_columns = " 0 0 0 0 0 0 1\n";
  const auto rows = read("1764000000.123456789" + pose_columns +
                         "1764000000.123456790" + pose_columns);
  ASSERT_EQ(rows.size(), 2U);
  EXPECT_EQ(rows[0].stamp_ns, 1'764'000'000'123'456'789);
  EXPECT_EQ(rows[1].stamp_ns, 1'764'000'000'123'456'790);
}

TEST(TumTrajectory, ReadsShortAndLongFractionsAndRoundsTheExtraDigits) {
  const std::string c = " 0 0 0 0 0 0 1\n";
  const std::vector<std::pair<std::string, std::int64_t>> cases = {
      {"7", 7'000'000'000},
      {"7.5", 7'500'000'000},
      {"8.000000001", 8'000'000'001},
      {"8.0000000014", 8'000'000'001},   // tenth digit below 5: down
      {"9.0000000015", 9'000'000'002},   // 5: up
      {"10.9999999996", 11'000'000'000}, // the carry reaches the seconds
      {"12.", 12'000'000'000}};
  for (const auto &[text, expected] : cases) {
    const auto rows = read(text + c);
    ASSERT_EQ(rows.size(), 1U) << text;
    EXPECT_EQ(rows[0].stamp_ns, expected) << text;
  }
}

TEST(TumTrajectory, WritesEightColumnsAndACanonicalQuaternion) {
  // 5 rad about a tilted axis: the matrix's quaternion has w = cos(2.5) < 0.
  Eigen::Affine3d T = Eigen::Affine3d::Identity();
  T.linear() = Eigen::AngleAxisd(5.0, Eigen::Vector3d(1, 2, 3).normalized())
                   .toRotationMatrix();
  T.translation() = Eigen::Vector3d(1, 2, 3);
  const auto lines = dataLines(write({{10, T}}));
  ASSERT_EQ(lines.size(), 1U);
  std::istringstream fields(lines[0]);
  std::vector<std::string> tokens;
  for (std::string token; fields >> token;) {
    tokens.push_back(token);
  }
  ASSERT_EQ(tokens.size(), 8U);
  const double qw = std::stod(tokens[7]);
  EXPECT_GE(qw, 0.0);
  const Eigen::Vector4d q(std::stod(tokens[4]), std::stod(tokens[5]),
                          std::stod(tokens[6]), qw);
  EXPECT_NEAR(q.norm(), 1.0, 1e-8);
  // The same rotation, whichever sign the quaternion had.
  EXPECT_LT(maxDifference(read(lines[0] + "\n")[0].pose, T), 2e-9);
  // Decimals: nine after the point everywhere.
  for (std::size_t i = 1; i < tokens.size(); ++i) {
    EXPECT_EQ(tokens[i].size() - tokens[i].find('.') - 1, 9U) << tokens[i];
  }
}

TEST(TumTrajectory, TheHeaderDescribesTheRun) {
  mslam::TumExportInfo info;
  info.strategy = mslam::SlamStrategy::PoseGraph;
  info.points_per_second = 200000;
  info.config_path = "config/mslam.jsonc";
  info.deskew = true;
  info.with_imu = true;
  info.seed_rows = 10;
  info.keyframes = 75;
  info.loop_edges = 32;
  info.scans_deskew_without_imu = 3;
  const auto lines = mslam::tumHeaderLines(info);
  std::string all;
  for (const auto &line : lines) {
    EXPECT_EQ(line.front(), '#');
    all += line + "\n";
  }
  for (const char *expected :
       {"columns: timestamp x y z qx qy qz qw",
        "last point (registration time)", "frame = map (loop-corrected",
        "LiDAR sensor frame", "points_per_second = 200000",
        "strategy = pose_graph", "config = config/mslam.jsonc", "rotation-only",
        "lags its rotation by about half a scan",
        "seed rows = 10 (identity, not registered, not deskewed)",
        "keyframes = 75, loop edges = 32", "no IMU sample = 3"}) {
    EXPECT_NE(all.find(expected), std::string::npos) << expected;
  }

  info.strategy = mslam::SlamStrategy::Odometry;
  info.deskew = false;
  info.config_path.clear();
  all.clear();
  for (const auto &line : mslam::tumHeaderLines(info)) {
    all += line + "\n";
  }
  EXPECT_NE(all.find("frame = odom"), std::string::npos);
  EXPECT_NE(all.find("average over the scan"), std::string::npos);
  EXPECT_EQ(all.find("rotation-only"), std::string::npos);
  EXPECT_EQ(all.find("config ="), std::string::npos);
  EXPECT_EQ(all.find("keyframes ="), std::string::npos);

  info.deskew = true;
  info.with_imu = false;
  all.clear();
  for (const auto &line : mslam::tumHeaderLines(info)) {
    all += line + "\n";
  }
  EXPECT_NE(all.find("average over the scan"), std::string::npos);
  EXPECT_EQ(all.find("rotation-only"), std::string::npos);
}

// The header of a mapping start is byte for byte what it was before the mode
// existed: tools and the saved references read these lines.
TEST(TumTrajectory, TheMappingHeaderIsUnchanged) {
  mslam::TumExportInfo info;
  info.points_per_second = 200000;
  const std::vector<std::string> expected{
      "# TUM trajectory written by mslam",
      "# columns: timestamp x y z qx qy qz qw",
      "# timestamp = time of the scan's last point (registration time), "
      "seconds",
      "# frame = odom (odometry strategy: no loop correction)",
      "# pose = LiDAR sensor frame in that frame (position in m, unit "
      "quaternion)",
      "# points_per_second = 200000",
      "# strategy = odometry",
      "# deskew = off: each pose is an average over the scan",
      "# seed rows = 0 (identity, not registered, not deskewed)",
      "# scans whose deskew found no IMU sample = 0"};
  EXPECT_EQ(mslam::tumHeaderLines(info), expected);

  // A map path only matters to a localization start.
  info.mode = mslam::SlamMode::Mapping;
  info.localization_map = "maps/house.ply";
  EXPECT_EQ(mslam::tumHeaderLines(info), expected);

  info.strategy = mslam::SlamStrategy::PoseGraph;
  const auto lines = mslam::tumHeaderLines(info);
  EXPECT_EQ(lines[3], "# frame = map (loop-corrected: each scan carries the "
                      "correction of its keyframe)");
}

TEST(TumTrajectory, ALocalizationHeaderNamesTheLocalizationMap) {
  mslam::TumExportInfo mapping;
  mapping.points_per_second = 200000;
  auto info = mapping;
  info.mode = mslam::SlamMode::Localization;
  info.localization_map = "maps/house.ply";
  const auto lines = mslam::tumHeaderLines(info);
  const auto reference = mslam::tumHeaderLines(mapping);
  ASSERT_EQ(lines.size(), reference.size());
  for (std::size_t i = 0; i < lines.size(); ++i) {
    if (lines[i].rfind("# frame =", 0) == 0) {
      EXPECT_EQ(lines[i],
                "# frame = map (localized against maps/house.ply, frozen)");
    } else {
      EXPECT_EQ(lines[i], reference[i]);
    }
  }
}

TEST(TumTrajectory, TheHeaderListsTheModeSegmentsOnlyAfterASwitch) {
  mslam::TumExportInfo info;
  info.points_per_second = 200000;
  const auto plain = mslam::tumHeaderLines(info);

  // One segment (the run's own mode): the header is the one it always was.
  info.mode_segments = {{mslam::SlamMode::Mapping, 1'500'000'000LL}};
  EXPECT_EQ(mslam::tumHeaderLines(info), plain);

  info.mode_segments = {{mslam::SlamMode::Mapping, 1'500'000'000LL},
                        {mslam::SlamMode::Localization, 2'250'000'001LL},
                        {mslam::SlamMode::Mapping, std::nullopt}};
  const auto lines = mslam::tumHeaderLines(info);
  ASSERT_EQ(lines.size(), plain.size() + 1);
  std::vector<std::string> modes;
  for (const auto &line : lines) {
    if (line.rfind("# modes =", 0) == 0) {
      modes.push_back(line);
    }
  }
  ASSERT_EQ(modes.size(), 1U);
  EXPECT_NE(modes[0].find("mapping from 1.500000000, localization from "
                          "2.250000001, mapping from (no scan)"),
            std::string::npos)
      << modes[0];

  // A localization start that switched says so in its frame line.
  info.mode = mslam::SlamMode::Localization;
  info.localization_map = "maps/house.ply";
  info.mode_segments = {{mslam::SlamMode::Localization, 1'000'000'000LL},
                        {mslam::SlamMode::Mapping, 2'000'000'000LL}};
  bool found = false;
  for (const auto &line : mslam::tumHeaderLines(info)) {
    if (line.rfind("# frame =", 0) == 0) {
      EXPECT_NE(line.find("maps/house.ply"), std::string::npos);
      EXPECT_NE(line.find("then switched"), std::string::npos) << line;
      found = true;
    }
  }
  EXPECT_TRUE(found);
}

TEST(TumTrajectory, ALocalizationHeaderNamesTheMapHashWhenKnown) {
  mslam::TumExportInfo info;
  info.mode = mslam::SlamMode::Localization;
  info.localization_map = "maps/house.ply";
  const auto without = mslam::tumHeaderLines(info);
  info.localization_map_hash = "0123456789abcdef";
  const auto with = mslam::tumHeaderLines(info);
  ASSERT_EQ(with.size(), without.size() + 1);
  std::size_t found = 0;
  for (const auto &line : with) {
    if (line.find("fnv1a64:0123456789abcdef") != std::string::npos) {
      EXPECT_EQ(line.rfind("# ", 0), 0U);
      EXPECT_NE(line.find("not cryptographic"), std::string::npos);
      ++found;
    }
  }
  EXPECT_EQ(found, 1U);
  // A mapping header never carries it.
  info.mode = mslam::SlamMode::Mapping;
  EXPECT_EQ(mslam::tumHeaderLines(info).size(), without.size());
}

TEST(TumTrajectory, TheHeaderNamesTheImuExtrinsicOnlyWhenSet) {
  mslam::TumExportInfo info;
  info.with_imu = true;
  const auto without = mslam::tumHeaderLines(info);
  info.imu_extrinsic = mslam::ImuExtrinsic{{0.011, 0.02329, -0.04412}, {}};
  const auto with = mslam::tumHeaderLines(info);
  ASSERT_EQ(with.size(), without.size() + 1);
  std::size_t found = 0;
  for (const auto &line : with) {
    if (line.starts_with("# imu extrinsic = ")) {
      EXPECT_NE(line.find("translation 0.011 0.02329 -0.04412 m, rotation 0 0 "
                          "0 rad"),
                std::string::npos)
          << line;
      ++found;
    }
  }
  EXPECT_EQ(found, 1U);
  // Without the IMU no sample was converted: no line.
  info.with_imu = false;
  info.deskew = false;
  mslam::TumExportInfo no_imu;
  EXPECT_EQ(mslam::tumHeaderLines(info), mslam::tumHeaderLines(no_imu));
}

TEST(TumTrajectory, TheHeaderNamesTheDeskewModeFirst) {
  mslam::TumExportInfo info;
  info.deskew = true;
  info.with_imu = true;
  info.points_per_second = 200000;
  const auto deskewLine = [](const mslam::TumExportInfo &i) {
    for (const auto &line : mslam::tumHeaderLines(i)) {
      if (line.starts_with("# deskew = ")) {
        return line;
      }
    }
    return std::string("(none)");
  };

  EXPECT_TRUE(deskewLine(info).starts_with("# deskew = rotation-only"));
  EXPECT_NE(deskewLine(info).find("lags its rotation by about half a scan"),
            std::string::npos);
  EXPECT_EQ(deskewLine(info).find("todo.md"), std::string::npos);

  info.deskew_translation = true;
  info.scans_translated = 1100;
  info.scans_rotation_only = 2;
  info.velocity_clamps = 1;
  info.points_selected = 7'888'924;
  info.points_deskewed = 7'888'000;
  EXPECT_TRUE(deskewLine(info).starts_with("# deskew = translation"));
  EXPECT_NE(deskewLine(info).find("IMU-predicted velocity at the scan end"),
            std::string::npos);
  EXPECT_NE(deskewLine(info).find("gyro bias subtracted"), std::string::npos);
  EXPECT_NE(deskewLine(info).find("the pose is the sensor's at the timestamp"),
            std::string::npos);
  std::string all;
  for (const auto &line : mslam::tumHeaderLines(info)) {
    all += line + "\n";
  }
  EXPECT_NE(all.find("translated = 1100, rotation-only (velocity not valid) = "
                     "2, velocity clamps = 1; points selected = 7888924, "
                     "deskewed = 7888000"),
            std::string::npos)
      << all;

  // The off modes: the switch alone does not make a translated trajectory.
  info.with_imu = false;
  EXPECT_TRUE(deskewLine(info).starts_with("# deskew = off"));
  info.with_imu = true;
  info.deskew = false;
  EXPECT_TRUE(deskewLine(info).starts_with("# deskew = off"));
  all.clear();
  for (const auto &line : mslam::tumHeaderLines(info)) {
    all += line + "\n";
  }
  EXPECT_EQ(all.find("velocity clamps"), std::string::npos);
}

TEST(TumTrajectory, ReaderSkipsBlankAndCommentLines) {
  const auto rows = read("# a comment\n\n   \n1.5 1 2 3 0 0 0 1\n"
                         "  # indented comment\n2.5 4 5 6 0 0 0 1\r\n");
  ASSERT_EQ(rows.size(), 2U);
  EXPECT_EQ(rows[0].stamp_ns, 1'500'000'000);
  EXPECT_EQ(rows[1].pose.translation(), Eigen::Vector3d(4, 5, 6));
  EXPECT_TRUE(read("# only a header\n").empty());
}

TEST(TumTrajectory, ReaderNormalisesTheQuaternion) {
  const auto rows = read("1 0 0 0 0 0 0.7071068 0.7071068\n");
  ASSERT_EQ(rows.size(), 1U);
  const Eigen::Matrix3d R = rows[0].pose.linear();
  EXPECT_NEAR((R * R.transpose() - Eigen::Matrix3d::Identity()).norm(), 0.0,
              1e-12);
  EXPECT_NEAR(R(0, 1), -1.0, 1e-6); // a quarter turn about z
}

TEST(TumTrajectory, ReaderErrorsNameTheFileAndTheLine) {
  const std::string good = "1.0 0 0 0 0 0 0 1\n";
  struct Case {
    std::string text;
    std::string line;    // "test.tum:<n>:"
    std::string message; // a part of the message
  };
  const std::vector<Case> cases = {
      {good + "2.0 0 0 0 0 0 0\n", "test.tum:2:", "got 7"},
      {good + "2.0 0 0 0 0 0 0 1 9\n", "test.tum:2:", "got 9"},
      {"1e9 0 0 0 0 0 0 1\n", "test.tum:1:", "malformed timestamp"},
      {"-1.0 0 0 0 0 0 0 1\n", "test.tum:1:", "malformed timestamp"},
      {"x 0 0 0 0 0 0 1\n", "test.tum:1:", "malformed timestamp"},
      {"1.0.5 0 0 0 0 0 0 1\n", "test.tum:1:", "malformed timestamp"},
      {"# c\n\n" + good + "2.0 0 abc 0 0 0 0 1\n",
       "test.tum:4:", "field 3 is not a number"},
      {good + "2.0 0 0 nan 0 0 0 1\n", "test.tum:2:", "not finite"},
      {good + "2.0 inf 0 0 0 0 0 1\n", "test.tum:2:", "not finite"},
      {good + "1.0 0 0 0 0 0 0 1\n", "test.tum:2:", "not greater"},
      {good + "0.5 0 0 0 0 0 0 1\n", "test.tum:2:", "not greater"},
      {"1.0 0 0 0 0 0 0 2\n", "test.tum:1:", "quaternion norm"},
      {"1.0 0 0 0 0 0 0 0\n", "test.tum:1:", "quaternion norm"},
  };
  for (const auto &c : cases) {
    const std::string message = errorOf(c.text);
    EXPECT_NE(message.find(c.line), std::string::npos) << c.text << message;
    EXPECT_NE(message.find(c.message), std::string::npos) << c.text << message;
  }
}

TEST(TumTrajectory, LoadNamesTheFileThatCannotBeOpened) {
  const auto path = std::filesystem::path("/nonexistent-dir/none.tum");
  try {
    mslam::loadTumTrajectory(path);
    FAIL() << "expected an exception";
  } catch (const std::runtime_error &error) {
    EXPECT_NE(std::string(error.what()).find(path.string()), std::string::npos);
  }
}

TEST(TumTrajectory, LoadReadsAWrittenFileAndNamesItInErrors) {
  const auto dir = std::filesystem::temp_directory_path();
  const auto good = dir / "mslam_test_trajectory_good.tum";
  const auto bad = dir / "mslam_test_trajectory_bad.tum";
  {
    std::ofstream(good) << write({{42, pose(1, 2, 3, 0.5)}});
    std::ofstream(bad) << "1.0 0 0 0 0 0 0 1\n1.0 0 0 0 0 0 0 1\n";
  }
  const auto rows = mslam::loadTumTrajectory(good);
  ASSERT_EQ(rows.size(), 1U);
  EXPECT_EQ(rows[0].stamp_ns, 42);
  try {
    mslam::loadTumTrajectory(bad);
    FAIL() << "expected an exception";
  } catch (const std::runtime_error &error) {
    EXPECT_NE(std::string(error.what()).find(bad.string() + ":2:"),
              std::string::npos)
        << error.what();
  }
  std::filesystem::remove(good);
  std::filesystem::remove(bad);
}

TEST(TumTrajectory, WriterRejectsANegativeStamp) {
  std::ostringstream out;
  const std::vector<StampedPose> rows = {{-1, pose(0, 0, 0, 0)}};
  EXPECT_THROW(mslam::writeTumTrajectory(out, {}, rows), std::invalid_argument);
}

TEST(TumTrajectory, ExportIsRefusedWithoutTheScanEndTimeOrTheLidar) {
  mslam::SlamConfiguration config;
  config.preprocessor.points_per_second = 200000;
  EXPECT_FALSE(mslam::tumExportRefusal(config).has_value());

  config.preprocessor.points_per_second = 0;
  const auto no_timing = mslam::tumExportRefusal(config);
  ASSERT_TRUE(no_timing.has_value());
  EXPECT_NE(no_timing->find("points_per_second"), std::string::npos);

  config.preprocessor.points_per_second = 200000;
  config.with_lidar = false;
  const auto no_lidar = mslam::tumExportRefusal(config);
  ASSERT_TRUE(no_lidar.has_value());
  EXPECT_NE(no_lidar->find("LiDAR"), std::string::npos);
}

} // namespace
