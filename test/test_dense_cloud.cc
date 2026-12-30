#include "DeskewScan.hh"
#include "JpegEncode.hh"
#include "mslam/slam/PlyIO.hh"

#include "mslam/slam/Deskew.hh"
#include "mslam/slam/ImuExtrinsic.hh"
#include "mslam/slam/Transform.hh"
#include "mslam/slam/dense/DenseCloudBuilder.hh"
#include "mslam/slam/dense/DenseCloudExport.hh"
#include "mslam/slam/dense/DenseCloudParameters.hh"
#include "mslam/slam/dense/DenseScanProcessor.hh"
#include "mslam/slam/dense/GlobalVoxelFilter.hh"

#include "msensor/file/file.hh"
#include "msensor/recorder/scan_recorder.hh"

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>

namespace {

using mslam::Point;
using mslam::PointCloud;

// Unique per process and per call (ctest runs the tests as parallel processes).
std::filesystem::path temporaryPath(const std::string &extension) {
  static std::atomic<unsigned> counter{0};
  return std::filesystem::temp_directory_path() /
         ("mslam_dense_cloud_" + std::to_string(::getpid()) + "_" +
          std::to_string(counter++) + extension);
}

// Removes the files it was given when the test ends.
struct TemporaryFiles {
  std::vector<std::filesystem::path> paths;
  std::filesystem::path make(const std::string &extension) {
    paths.push_back(temporaryPath(extension));
    return paths.back();
  }
  ~TemporaryFiles() {
    for (const auto &path : paths) {
      std::error_code ignored;
      std::filesystem::remove(path, ignored);
    }
  }
};

Point makePoint(float x, float y, float z, float intensity = 100.0F) {
  Point point;
  point.x = x;
  point.y = y;
  point.z = z;
  point.intensity = intensity;
  return point;
}

bool samePoint(const Point &a, const Point &b) {
  return std::memcmp(&a, &b, sizeof(Point)) == 0;
}

void expectSameCloud(const PointCloud &actual, const PointCloud &expected) {
  ASSERT_EQ(actual.size(), expected.size());
  for (std::size_t i = 0; i < actual.size(); ++i) {
    EXPECT_TRUE(samePoint(actual[i], expected[i])) << "point " << i;
  }
}

msensor::IMUData makeImu(std::uint64_t timestamp_ns, float gx, float gy,
                         float gz) {
  msensor::IMUData data{};
  data.header.timestamp = timestamp_ns;
  data.gx = gx;
  data.gy = gy;
  data.gz = gz;
  return data;
}

mslam::Scan makeScan(std::uint64_t timestamp_ns, PointCloud points) {
  mslam::Scan scan;
  scan.header.timestamp = timestamp_ns;
  scan.header.sequence_number = static_cast<std::uint32_t>(timestamp_ns);
  scan.points = std::move(points);
  return scan;
}

mslam::Trajectory parse(const std::string &text) {
  std::istringstream input(text);
  return mslam::parseTrajectoryCsv(input, "traj.csv");
}

std::string parseError(const std::string &text) {
  try {
    parse(text);
  } catch (const std::runtime_error &error) {
    return error.what();
  }
  return "";
}

// --- trajectory CSV ---------------------------------------------------------

TEST(TrajectoryCsv, FindsTheColumnsByNameInAnyOrderAndIgnoresTheOthers) {
  const auto trajectory = parse("vx,yaw,timestamp_ns,x,pitch,y,roll,z,name\n"
                                "9,0.3,1000,1.5,0.2,-2.5,0.1,3.5,foo\n"
                                "9,0.0,2000,0,0,0,0,0,bar\n");
  ASSERT_EQ(trajectory.size(), 2U);
  const auto index = trajectory.find(1000);
  ASSERT_TRUE(index.has_value());
  const auto &row = trajectory.row(*index);
  EXPECT_EQ(row.timestamp_ns, 1000U);
  EXPECT_EQ(row.x, 1.5);
  EXPECT_EQ(row.y, -2.5);
  EXPECT_EQ(row.z, 3.5);
  EXPECT_EQ(row.roll, 0.1);
  EXPECT_EQ(row.pitch, 0.2);
  EXPECT_EQ(row.yaw, 0.3);
  EXPECT_TRUE(
      row.pose().isApprox(mslam::toAffine(1.5, -2.5, 3.5, 0.1, 0.2, 0.3), 0.0));
  EXPECT_FALSE(trajectory.find(1500).has_value());
}

TEST(TrajectoryCsv, ReadsWhatBenchSlamWritesWithItsEmptyLastColumns) {
  const auto trajectory = parse(
      "timestamp_ns,x,y,z,roll,pitch,yaw,vx,vy,vz,bgx,bgy,bgz,bax,bay,baz,"
      "first_round_mm,first_round_mrad\r\n"
      "100,0.1,0.2,0.3,0.01,0.02,0.03,0,0,0,0,0,0,0,0,0,1.5,2.5\r\n"
      "200,0.4,0.5,0.6,0.04,0.05,0.06,0,0,0,0,0,0,0,0,0,,\r\n"
      "\r\n");
  ASSERT_EQ(trajectory.size(), 2U);
  EXPECT_EQ(trajectory.row(1).timestamp_ns, 200U);
  EXPECT_EQ(trajectory.row(1).yaw, 0.06);
}

TEST(TrajectoryCsv, AHeaderOnlyFileIsAnEmptyTrajectory) {
  EXPECT_EQ(parse("timestamp_ns,x,y,z,roll,pitch,yaw\n").size(), 0U);
}

TEST(TrajectoryCsv, AMissingColumnNamesItAndTheHeaderLine) {
  const auto message =
      parseError("timestamp_ns,x,y,z,roll,pitch\n1,0,0,0,0,0\n");
  EXPECT_NE(message.find("traj.csv:1"), std::string::npos) << message;
  EXPECT_NE(message.find("yaw"), std::string::npos) << message;
}

TEST(TrajectoryCsv, AnEmptyFileIsAnError) { EXPECT_NE(parseError(""), ""); }

TEST(TrajectoryCsv, ARepeatedColumnIsAnError) {
  EXPECT_NE(parseError("timestamp_ns,x,y,z,roll,pitch,yaw,x\n"), "");
}

TEST(TrajectoryCsv, AMalformedNumberNamesTheLine) {
  const std::string header = "timestamp_ns,x,y,z,roll,pitch,yaw\n";
  auto message = parseError(header + "1,0,0,0,0,0,0\n2,0,abc,0,0,0,0\n");
  EXPECT_NE(message.find("traj.csv:3"), std::string::npos) << message;
  EXPECT_NE(message.find("y"), std::string::npos) << message;
  // Trailing garbage, an empty field, a non-finite value and a bad timestamp.
  EXPECT_NE(parseError(header + "1,0.5x,0,0,0,0,0\n").find("traj.csv:2"),
            std::string::npos);
  EXPECT_NE(parseError(header + "1,,0,0,0,0,0\n").find("traj.csv:2"),
            std::string::npos);
  EXPECT_NE(parseError(header + "1,nan,0,0,0,0,0\n").find("traj.csv:2"),
            std::string::npos);
  EXPECT_NE(parseError(header + "1.5,0,0,0,0,0,0\n").find("timestamp_ns"),
            std::string::npos);
  EXPECT_NE(parseError(header + "-1,0,0,0,0,0,0\n").find("timestamp_ns"),
            std::string::npos);
}

TEST(TrajectoryCsv, ARowWithTooFewFieldsNamesTheLine) {
  const auto message =
      parseError("timestamp_ns,x,y,z,roll,pitch,yaw\n1,0,0,0\n");
  EXPECT_NE(message.find("traj.csv:2"), std::string::npos) << message;
}

TEST(TrajectoryCsv, ADuplicateTimestampNamesBothLines) {
  const auto message = parseError("timestamp_ns,x,y,z,roll,pitch,yaw\n"
                                  "5,0,0,0,0,0,0\n"
                                  "6,0,0,0,0,0,0\n"
                                  "5,1,1,1,0,0,0\n");
  EXPECT_NE(message.find("traj.csv:4"), std::string::npos) << message;
  EXPECT_NE(message.find("line 2"), std::string::npos) << message;
}

TEST(TrajectoryCsv, LoadingAMissingFileThrows) {
  EXPECT_THROW(mslam::loadTrajectoryCsv(temporaryPath(".csv")),
               std::runtime_error);
}

// --- per-scan processing ----------------------------------------------------

mslam::DenseCloudParameters noFilters() {
  mslam::DenseCloudParameters parameters;
  parameters.min_distance = -1.0F; // the range test off
  return parameters;
}

PointCloud process(const mslam::DenseCloudParameters &parameters,
                   const PointCloud &points,
                   const Eigen::Affine3d &pose = Eigen::Affine3d::Identity(),
                   const std::vector<msensor::IMUData> &imu = {}) {
  mslam::DenseScanProcessor processor(parameters);
  PointCloud out;
  processor.process(makeScan(0, points), imu, pose, out);
  return out;
}

TEST(DenseScanProcessor, WithoutAnImuWindowThePointsAreOnlyFilteredAndMoved) {
  auto parameters = noFilters();
  parameters.deskew = true; // on, but there is nothing to deskew with
  parameters.points_per_second = 2;
  parameters.min_distance = 1.0F;
  const PointCloud points = {makePoint(0.5F, 0, 0, 7.0F),
                             makePoint(2.0F, 0, 0, 8.0F),
                             makePoint(0, 3.0F, 0, 9.0F)};
  const auto pose = mslam::toAffine(1.0, 2.0, 3.0, 0.0, 0.0, M_PI / 2);

  mslam::DenseScanProcessor processor(parameters);
  PointCloud out;
  EXPECT_FALSE(processor.process(makeScan(0, points), {}, pose, out));

  PointCloud expected = {points[1], points[2]};
  mslam::transformCloud(pose, expected);
  expectSameCloud(out, expected);
  EXPECT_EQ(out[0].intensity, 8.0F);
  EXPECT_EQ(out[1].intensity, 9.0F);
}

TEST(DenseScanProcessor, DeskewedPointsAreFilteredThenMovedByThePose) {
  auto parameters = noFilters();
  parameters.deskew = true;
  parameters.points_per_second = 2; // 0.5 s between points
  parameters.min_distance = 0.5F;
  parameters.min_intensity = 5.0F;
  // A scan of 3 points over 1 s, rotating about z at 1 rad/s.
  const auto scan =
      makeScan(0, {makePoint(1, 0, 0, 10.0F), makePoint(1, 0, 0, 1.0F),
                   makePoint(1, 0, 0, 20.0F)});
  const std::vector<msensor::IMUData> imu = {
      makeImu(0, 0, 0, 1.0F), makeImu(500'000'000ULL, 0, 0, 1.0F),
      makeImu(1'000'000'000ULL, 0, 0, 1.0F)};
  const auto pose = mslam::toAffine(0.5, -1.0, 2.0, 0.1, 0.2, 0.3);

  mslam::DenseScanProcessor processor(parameters);
  PointCloud out;
  ASSERT_TRUE(processor.process(scan, imu, pose, out));

  const auto deskewed = test::deskew(scan, imu, 0.5);
  ASSERT_EQ(deskewed->points.size(), 3U);
  // The first point really moved (so the test would notice no deskew).
  ASSERT_NE(deskewed->points[0].y, 0.0F);
  PointCloud expected = {deskewed->points[0], deskewed->points[2]}; // 1 < 5
  mslam::transformCloud(pose, expected);
  expectSameCloud(out, expected);
}

TEST(DenseScanProcessor, NoDeskewKeepsTheRecordedPoints) {
  auto parameters = noFilters();
  parameters.deskew = false;
  parameters.points_per_second = 2;
  const PointCloud points = {makePoint(1, 0, 0), makePoint(1, 0, 0),
                             makePoint(1, 0, 0)};
  const std::vector<msensor::IMUData> imu = {
      makeImu(0, 0, 0, 1.0F), makeImu(1'000'000'000ULL, 0, 0, 1.0F)};
  expectSameCloud(process(parameters, points, Eigen::Affine3d::Identity(), imu),
                  points);
}

TEST(DenseScanProcessor, MinDistanceKeepsExactlyTheThresholdAndAboveStrictly) {
  auto parameters = noFilters();
  parameters.min_distance = 1.0F;
  const PointCloud points = {makePoint(0.999F, 0, 0), makePoint(1.0F, 0, 0),
                             makePoint(0, 0, 1.001F)};
  expectSameCloud(process(parameters, points), {points[1], points[2]});
}

TEST(DenseScanProcessor, MinDistanceZeroKeepsEverythingButNaNAndMisses) {
  auto parameters = noFilters();
  parameters.min_distance = 0.0F;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const PointCloud points = {makePoint(0, 0, 0), makePoint(nan, 0, 0),
                             makePoint(0.001F, 0, 0), makePoint(1, 0, 0)};
  // As VoxelFilter: the test runs from 0 up, and NaN fails it. The miss at
  // (0, 0, 0) passes the distance test but is dropped as a miss.
  expectSameCloud(process(parameters, points), {points[2], points[3]});
  // Negative: the distance test is off, the miss is still dropped.
  parameters.min_distance = -1.0F;
  const auto without_test = process(parameters, points);
  ASSERT_EQ(without_test.size(), 3U);
  EXPECT_TRUE(std::isnan(without_test[0].x));
}

TEST(DenseScanProcessor, MaxDistanceKeepsExactlyTheThresholdAndBelow) {
  auto parameters = noFilters();
  parameters.max_distance = 2.0F;
  const PointCloud points = {makePoint(1.999F, 0, 0), makePoint(2.0F, 0, 0),
                             makePoint(0, 2.001F, 0), makePoint(0, 0, -5.0F)};
  expectSameCloud(process(parameters, points), {points[0], points[1]});
  // 3-4-5 triangle: the distance is the norm, not a component.
  parameters.max_distance = 5.0F;
  const PointCloud triangle = {makePoint(3, 4, 0), makePoint(3, 4.1F, 0)};
  expectSameCloud(process(parameters, triangle), {triangle[0]});
  parameters.max_distance = 0.0F; // off
  EXPECT_EQ(process(parameters, points).size(), 4U);
}

TEST(DenseScanProcessor, MinIntensityKeepsExactlyTheThresholdAndAbove) {
  auto parameters = noFilters();
  parameters.min_intensity = 50.0F;
  const PointCloud points = {makePoint(1, 0, 0, 49.9F),
                             makePoint(1, 0, 0, 50.0F),
                             makePoint(1, 0, 0, 51.0F)};
  expectSameCloud(process(parameters, points), {points[1], points[2]});
  parameters.min_intensity = 0.0F; // off
  EXPECT_EQ(process(parameters, points).size(), 3U);
}

TEST(DenseScanProcessor,
     TheIntensityTestRunsOnEveryPointNotOnAVoxelRepresentative) {
  // Two points of one 10 cm voxel, the first below the threshold: the
  // pipeline's filter would drop both, here the second one stays.
  auto parameters = noFilters();
  parameters.min_intensity = 50.0F;
  const PointCloud points = {makePoint(1.01F, 0, 0, 10.0F),
                             makePoint(1.02F, 0, 0, 90.0F)};
  expectSameCloud(process(parameters, points), {points[1]});
}

TEST(DenseScanProcessor, TheTransformIsTransformCloudOfTheFilteredPoints) {
  const PointCloud points = {makePoint(1, 2, 3, 4), makePoint(-1, 0.5F, 2, 5)};
  const auto pose = mslam::toAffine(10, 20, 30, 0.3, -0.2, 1.1);
  PointCloud expected = points;
  mslam::transformCloud(pose, expected);
  expectSameCloud(process(noFilters(), points, pose), expected);
}

TEST(DenseCloudParametersTest, TakeWhatThePipelineUsesFromTheConfig) {
  mslam::SlamConfiguration config;
  config.with_imu = true;
  config.preprocessor.deskew = true;
  config.preprocessor.points_per_second = 200000;
  config.preprocessor.min_distance_to_center = 1.5F;
  config.preprocessor.min_intensity = 40.0F;
  const auto parameters = mslam::DenseCloudParameters::fromConfig(config);
  EXPECT_TRUE(parameters.with_imu);
  EXPECT_TRUE(parameters.deskew);
  EXPECT_EQ(parameters.points_per_second, 200000U);
  EXPECT_EQ(parameters.min_distance, 1.5F);
  EXPECT_EQ(parameters.min_intensity, 40.0F);
  EXPECT_EQ(parameters.max_distance, 0.0F);
  EXPECT_EQ(parameters.voxel_size, 0.0F);
  EXPECT_EQ(parameters.every, 1U);
  EXPECT_FALSE(parameters.deskew_translation);
  EXPECT_EQ(parameters.max_time_diff_ns, 1'000'000U);
  config.preprocessor.deskew_translation = true;
  EXPECT_TRUE(
      mslam::DenseCloudParameters::fromConfig(config).deskew_translation);
  EXPECT_FALSE(parameters.imu_extrinsic.has_value());
  config.imu_acceleration_scale = 9.80665;
  config.imu_extrinsic = mslam::ImuExtrinsic{{0.1, 0.2, 0.3}, {0.0, 0.0, 1.0}};
  const auto with_extrinsic = mslam::DenseCloudParameters::fromConfig(config);
  ASSERT_TRUE(with_extrinsic.imu_extrinsic.has_value());
  EXPECT_EQ(with_extrinsic.imu_extrinsic->translation,
            config.imu_extrinsic->translation);
  EXPECT_EQ(with_extrinsic.imu_extrinsic->rotation,
            config.imu_extrinsic->rotation);
  EXPECT_EQ(with_extrinsic.imu_acceleration_scale, 9.80665);
}

// --- global voxel thinning --------------------------------------------------

TEST(GlobalVoxelFilter, KeepsTheFirstPointOfEachVoxelAcrossClouds) {
  mslam::GlobalVoxelFilter filter(0.1F);
  PointCloud first = {makePoint(0.01F, 0.01F, 0.01F, 1), // voxel (0,0,0)
                      makePoint(0.05F, 0.05F, 0.05F, 2), // same voxel
                      makePoint(0.15F, 0.0F, 0.0F, 3),   // (1,0,0)
                      makePoint(-0.01F, 0.0F, 0.0F, 4)}; // (-1,0,0)
  filter.apply(first);
  ASSERT_EQ(first.size(), 3U);
  EXPECT_EQ(first[0].intensity, 1.0F);
  EXPECT_EQ(first[1].intensity, 3.0F);
  EXPECT_EQ(first[2].intensity, 4.0F);

  PointCloud second = {makePoint(0.02F, 0.02F, 0.02F, 5), // seen in `first`
                       makePoint(0.0F, 0.25F, 0.0F, 6),   // new (0,2,0)
                       makePoint(0.01F, 0.26F, 0.0F, 7)}; // same, in this one
  filter.apply(second);
  ASSERT_EQ(second.size(), 1U);
  EXPECT_EQ(second[0].intensity, 6.0F);
  EXPECT_EQ(filter.occupiedVoxels(), 4U);
}

TEST(GlobalVoxelFilter, KeepsTheColorOfEachPointItKeeps) {
  mslam::GlobalVoxelFilter filter(1.0F);
  PointCloud cloud = {makePoint(0.1F, 0, 0, 1), makePoint(0.2F, 0, 0, 2),
                      makePoint(1.1F, 0, 0, 3)};
  std::vector<mslam::Rgb> colors = {{1, 1, 1}, {2, 2, 2}, {3, 3, 3}};
  filter.apply(cloud, colors);
  ASSERT_EQ(cloud.size(), 2U);
  EXPECT_EQ(cloud[1].intensity, 3.0F);
  EXPECT_EQ(colors, (std::vector<mslam::Rgb>{{1, 1, 1}, {3, 3, 3}}));
  // The voxels stay taken for the plain overload.
  PointCloud next = {makePoint(0.3F, 0, 0, 4), makePoint(2.1F, 0, 0, 5)};
  filter.apply(next);
  ASSERT_EQ(next.size(), 1U);
  EXPECT_EQ(next[0].intensity, 5.0F);
}

TEST(GlobalVoxelFilter, DropsPointsWhoseVoxelDoesNotFitAnInt) {
  mslam::GlobalVoxelFilter filter(0.1F);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  PointCloud cloud = {makePoint(1e20F, 0, 0), makePoint(nan, 0, 0),
                      makePoint(1, 0, 0, 9)};
  filter.apply(cloud);
  ASSERT_EQ(cloud.size(), 1U);
  EXPECT_EQ(cloud[0].intensity, 9.0F);
}

TEST(GlobalVoxelFilter, RejectsABadVoxelSize) {
  EXPECT_THROW(mslam::GlobalVoxelFilter(0.0F), std::invalid_argument);
  EXPECT_THROW(mslam::GlobalVoxelFilter(-1.0F), std::invalid_argument);
  // Braces, not parentheses: clang parses the parenthesised form as a
  // declaration of std::numeric_limits<float>::infinity and rejects it.
  EXPECT_THROW(mslam::GlobalVoxelFilter{std::numeric_limits<float>::infinity()},
               std::invalid_argument);
}

// --- streaming PLY writer ---------------------------------------------------

PointCloud makeCloud(std::size_t count, float base) {
  PointCloud cloud;
  for (std::size_t i = 0; i < count; ++i) {
    const auto f = base + static_cast<float>(i);
    cloud.push_back(makePoint(f, -f, 0.5F * f, 2.0F * f));
  }
  return cloud;
}

// The header as PLYLoader reads it: lines trimmed, split on whitespace, the
// element count through parseInt (base 10, stops at the first non-digit).
struct LoaderHeader {
  std::string format;
  std::string element;
  long long count = -1;
  std::size_t properties = 0;
  std::size_t body_start = 0;
};

LoaderHeader loaderHeader(const std::filesystem::path &path) {
  std::ifstream in(path, std::ios::binary);
  std::string content((std::istreambuf_iterator<char>(in)),
                      std::istreambuf_iterator<char>());
  const auto end = content.find("end_header\n");
  EXPECT_NE(end, std::string::npos);
  LoaderHeader header;
  header.body_start = end + std::string("end_header\n").size();
  std::istringstream lines(content.substr(0, end));
  std::string line;
  const std::regex whitespace("\\s+");
  while (std::getline(lines, line)) {
    const auto first = line.find_first_not_of(" \t\r");
    if (first == std::string::npos) {
      continue;
    }
    line = line.substr(first, line.find_last_not_of(" \t\r") - first + 1);
    const std::vector<std::string> tokens(
        std::sregex_token_iterator(line.begin(), line.end(), whitespace, -1),
        std::sregex_token_iterator());
    if (tokens[0] == "format") {
      header.format = tokens[1];
    } else if (tokens[0] == "element") {
      header.element = tokens[1];
      header.count = std::stoll(tokens[2], nullptr, 10);
    } else if (tokens[0] == "property") {
      ++header.properties;
    }
  }
  return header;
}

TEST(PlyPointCloudWriter, AnEmptyFileReadsBackAsNoPoints) {
  TemporaryFiles files;
  const auto path = files.make(".ply");
  std::uintmax_t bytes = 0;
  {
    mslam::PlyPointCloudWriter writer(path);
    bytes = writer.finish();
  }
  EXPECT_EQ(std::filesystem::file_size(path), bytes);
  EXPECT_TRUE(mslam::readPlyPointCloud(path).empty());
  EXPECT_EQ(loaderHeader(path).count, 0);
}

TEST(PlyPointCloudWriter, ChunksAreConcatenatedAndTheCountIsPatched) {
  TemporaryFiles files;
  const auto path = files.make(".ply");
  const auto a = makeCloud(3, 1.0F);
  const auto b = makeCloud(0, 0.0F);
  const auto c = makeCloud(5, 10.0F);
  const auto d = makeCloud(1, 100.0F);
  mslam::PlyPointCloudWriter writer(path);
  writer.write(a);
  writer.write(b);
  writer.write(c);
  writer.write(d);
  EXPECT_EQ(writer.pointCount(), 9U);
  const auto bytes = writer.finish();

  EXPECT_EQ(std::filesystem::file_size(path), bytes);
  PointCloud expected = a;
  expected.insert(expected.end(), c.begin(), c.end());
  expected.insert(expected.end(), d.begin(), d.end());
  expectSameCloud(mslam::readPlyPointCloud(path), expected);
}

TEST(PlyPointCloudWriter, TheFileParsesWithTheRulesOfThreeJsPlyLoader) {
  TemporaryFiles files;
  const auto path = files.make(".ply");
  mslam::PlyPointCloudWriter writer(path);
  const auto cloud = makeCloud(12, 1.0F);
  writer.write(cloud);
  const auto bytes = writer.finish();

  const auto header = loaderHeader(path);
  EXPECT_EQ(header.format, "binary_little_endian");
  EXPECT_EQ(header.element, "vertex");
  EXPECT_EQ(header.count, 12);
  EXPECT_EQ(header.properties, 4U);
  // The body starts where the header ends and holds exactly `count` rows.
  EXPECT_EQ(bytes, header.body_start + 12 * sizeof(Point));
}

TEST(PlyPointCloudWriter, TheCountFieldHasAFixedWidthSoTheHeaderNeverMoves) {
  TemporaryFiles files;
  const auto empty = files.make(".ply");
  const auto some = files.make(".ply");
  mslam::PlyPointCloudWriter(empty).finish();
  mslam::PlyPointCloudWriter writer(some);
  writer.write(makeCloud(1234, 0.0F));
  writer.finish();
  EXPECT_EQ(loaderHeader(empty).body_start, loaderHeader(some).body_start);
}

TEST(PlyPointCloudWriter, WritesTheSamePointsAsWritePlyPointCloud) {
  TemporaryFiles files;
  const auto streamed = files.make(".ply");
  const auto whole = files.make(".ply");
  const auto cloud = makeCloud(7, 3.0F);
  mslam::PlyPointCloudWriter writer(streamed);
  writer.write(std::span<const Point>(cloud).first(4));
  writer.write(std::span<const Point>(cloud).subspan(4));
  writer.finish();
  mslam::writePlyPointCloud(whole, cloud);
  expectSameCloud(mslam::readPlyPointCloud(streamed),
                  mslam::readPlyPointCloud(whole));
}

TEST(PlyPointCloudWriter, WritePlyPointCloudKeepsItsHeaderBytes) {
  TemporaryFiles files;
  const auto path = files.make(".ply");
  mslam::writePlyPointCloud(path, makeCloud(2, 0.0F));
  std::ifstream in(path, std::ios::binary);
  std::string head(200, '\0');
  in.read(head.data(), static_cast<std::streamsize>(head.size()));
  EXPECT_EQ(head.substr(0, head.find("end_header\n") + 11),
            "ply\nformat binary_little_endian 1.0\nelement vertex 2\n"
            "property float x\nproperty float y\nproperty float z\n"
            "property float intensity\nend_header\n");
}

TEST(PlyPointCloudWriter, WritesTheColorsAfterTheFloats) {
  TemporaryFiles files;
  const auto path = files.make(".ply");
  const auto cloud = makeCloud(3, 1.0F);
  const std::vector<mslam::Rgb> colors = {{1, 2, 3}, {4, 5, 6}, {250, 0, 255}};
  mslam::PlyPointCloudWriter writer(path, {}, mslam::PlyColors::PerPoint);
  writer.write(std::span(cloud).first(1), std::span(colors).first(1));
  writer.write(std::span(cloud).subspan(1), std::span(colors).subspan(1));
  const auto bytes = writer.finish();
  EXPECT_EQ(std::filesystem::file_size(path), bytes);
  expectSameCloud(mslam::readPlyPointCloud(path), cloud);

  const auto header = loaderHeader(path);
  EXPECT_EQ(header.count, 3);
  EXPECT_EQ(header.properties, 7U);
  constexpr std::size_t k_row = sizeof(Point) + 3;
  ASSERT_EQ(bytes, header.body_start + 3 * k_row);
  std::ifstream in(path, std::ios::binary);
  std::string file((std::istreambuf_iterator<char>(in)), {});
  EXPECT_NE(file.find("property float intensity\nproperty uchar red\n"
                      "property uchar green\nproperty uchar blue\n"
                      "end_header\n"),
            std::string::npos);
  for (std::size_t i = 0; i < colors.size(); ++i) {
    mslam::Rgb color;
    std::memcpy(&color,
                file.data() + header.body_start + i * k_row + sizeof(Point), 3);
    EXPECT_EQ(color, colors[i]) << "point " << i;
  }
}

TEST(PlyPointCloudWriter, TakesOneColorPerPointOrNone) {
  TemporaryFiles files;
  const auto cloud = makeCloud(2, 1.0F);
  const std::vector<mslam::Rgb> one(1);
  const std::vector<mslam::Rgb> two(2);
  mslam::PlyPointCloudWriter colored(files.make(".ply"), {},
                                     mslam::PlyColors::PerPoint);
  EXPECT_THROW(colored.write(cloud), std::invalid_argument);
  EXPECT_THROW(colored.write(cloud, one), std::invalid_argument);
  EXPECT_NO_THROW(colored.write(cloud, two));
  mslam::PlyPointCloudWriter plain(files.make(".ply"));
  EXPECT_THROW(plain.write(cloud, two), std::invalid_argument);
  EXPECT_EQ(plain.pointCount(), 0U);
}

TEST(PlyPointCloudWriter, UseAfterFinishAndUnwritablePathsThrow) {
  TemporaryFiles files;
  const auto path = files.make(".ply");
  mslam::PlyPointCloudWriter writer(path);
  writer.finish();
  EXPECT_THROW(writer.write(makeCloud(1, 0.0F)), std::runtime_error);
  EXPECT_THROW(writer.finish(), std::runtime_error);
  EXPECT_THROW(mslam::PlyPointCloudWriter("/nonexistent_dir_mslam/out.ply"),
               std::runtime_error);
}

TEST(PlyPointCloudWriter, ACountThatDoesNotFitTheHeaderFieldIsRejected) {
  TemporaryFiles files;
  mslam::PlyPointCloudWriter writer(files.make(".ply"));
  writer.write(makeCloud(2, 0.0F));
  // Rejected before the points are read, so the span can lie about its size.
  const PointCloud one = makeCloud(1, 0.0F);
  const std::span<const Point> huge(one.data(),
                                    mslam::PlyPointCloudWriter::kMaxPoints);
  EXPECT_THROW(writer.write(huge), std::runtime_error);
  EXPECT_EQ(writer.pointCount(), 2U);
  writer.finish();
}

// --- the builder ------------------------------------------------------------

mslam::Trajectory makeTrajectory(
    const std::vector<std::pair<std::uint64_t, double>> &x_by_timestamp) {
  mslam::Trajectory trajectory;
  for (const auto &[timestamp, x] : x_by_timestamp) {
    mslam::TrajectoryRow row;
    row.timestamp_ns = timestamp;
    row.x = x;
    trajectory.add(row);
  }
  return trajectory;
}

TEST(DenseCloudBuilder, UsesTheScansWithAPoseAndCountsTheRowsThatMatchedNone) {
  const auto trajectory = makeTrajectory({{100, 1.0}, {300, 3.0}, {999, 9.0}});
  std::vector<PointCloud> clouds;
  mslam::DenseCloudBuilder builder(
      noFilters(), trajectory,
      [&](const PointCloud &cloud) { clouds.push_back(cloud); }, nullptr);
  builder.pushScan(makeScan(100, {makePoint(1, 0, 0)}));
  builder.pushScan(makeScan(200, {makePoint(2, 0, 0)}));
  builder.pushScan(makeScan(250, {})); // empty: skipped
  builder.pushScan(makeScan(300, {makePoint(3, 0, 0)}));
  builder.finish();

  ASSERT_EQ(clouds.size(), 2U);
  EXPECT_EQ(clouds[0][0].x, 2.0F); // 1 + 1
  EXPECT_EQ(clouds[1][0].x, 6.0F); // 3 + 3
  const auto &stats = builder.stats();
  EXPECT_EQ(stats.scans, 4U);
  EXPECT_EQ(stats.scans_with_pose, 2U);
  EXPECT_EQ(stats.scans_used, 2U);
  EXPECT_EQ(stats.scans_deskewed, 0U);
  EXPECT_EQ(stats.points_read, 2U);
  EXPECT_EQ(stats.points_kept, 2U);
  EXPECT_EQ(builder.unmatchedRows(), 1U);
  EXPECT_EQ(builder.syncStats().scans, 0U); // no IMU: no windows
}

TEST(DenseCloudBuilder, EveryUsesEveryNthScanThatHasAPose) {
  const auto trajectory =
      makeTrajectory({{1, 0}, {2, 0}, {4, 0}, {5, 0}, {6, 0}});
  auto parameters = noFilters();
  parameters.every = 2;
  std::vector<std::uint64_t> used; // x of each cloud's point = scan id
  mslam::DenseCloudBuilder builder(
      parameters, trajectory,
      [&](const PointCloud &cloud) {
        used.push_back(static_cast<std::uint64_t>(cloud[0].x));
      },
      nullptr);
  for (std::uint64_t id = 1; id <= 6; ++id) { // scan 3 has no pose
    builder.pushScan(makeScan(id, {makePoint(static_cast<float>(id), 0, 0)}));
  }
  builder.finish();
  EXPECT_EQ(used, (std::vector<std::uint64_t>{1, 4, 6}));
  EXPECT_EQ(builder.stats().scans_with_pose, 5U);
  EXPECT_EQ(builder.stats().scans_used, 3U);
  EXPECT_EQ(builder.unmatchedRows(), 0U); // skipped by `every` is not unmatched
}

TEST(DenseCloudBuilder, TheVoxelThinningRunsOverTheWholeCloudInOutputOrder) {
  const auto trajectory = makeTrajectory({{1, 0.0}, {2, 0.0}});
  auto parameters = noFilters();
  parameters.voxel_size = 0.5F;
  PointCloud all;
  mslam::DenseCloudBuilder builder(
      parameters, trajectory,
      [&](const PointCloud &cloud) {
        all.insert(all.end(), cloud.begin(), cloud.end());
      },
      nullptr);
  builder.pushScan(
      makeScan(1, {makePoint(0.1F, 0, 0, 1), makePoint(0.2F, 0, 0, 2),
                   makePoint(0.6F, 0, 0, 3)}));
  builder.pushScan(
      makeScan(2, {makePoint(0.3F, 0, 0, 4), makePoint(0.7F, 0, 0, 5),
                   makePoint(1.1F, 0, 0, 6)}));
  builder.finish();
  ASSERT_EQ(all.size(), 3U);
  EXPECT_EQ(all[0].intensity, 1.0F);
  EXPECT_EQ(all[1].intensity, 3.0F);
  EXPECT_EQ(all[2].intensity, 6.0F);
  EXPECT_EQ(builder.stats().points_read, 6U);
  EXPECT_EQ(builder.stats().points_kept, 3U);
}

TEST(DenseCloudBuilder, AScanWaitsForTheImuAndIsDeskewedWithItsWindow) {
  // 3 points 0.5 s apart: t_end = 1 s. The scan is held until a sample at or
  // after t_end arrives; the window is the samples up to t_end.
  mslam::DenseCloudParameters parameters = noFilters();
  parameters.with_imu = true;
  parameters.deskew = true;
  parameters.points_per_second = 2;
  const auto trajectory = makeTrajectory({{0, 0.0}});
  const auto scan =
      makeScan(0, {makePoint(1, 0, 0), makePoint(1, 0, 0), makePoint(1, 0, 0)});
  std::vector<msensor::IMUData> imu;
  for (std::uint64_t t = 0; t <= 1'500'000'000ULL; t += 250'000'000ULL) {
    imu.push_back(makeImu(t, 0, 0, 1.0F));
  }

  std::vector<PointCloud> clouds;
  mslam::DenseCloudBuilder builder(
      parameters, trajectory,
      [&](const PointCloud &cloud) { clouds.push_back(cloud); }, nullptr);
  builder.pushScan(scan);
  for (const auto &sample : imu) {
    EXPECT_TRUE(clouds.empty() || sample.header.timestamp >= 1'000'000'000ULL);
    builder.pushImu(sample);
  }
  ASSERT_EQ(clouds.size(), 1U); // emitted once the IMU reached t_end
  EXPECT_EQ(builder.stats().scans_deskewed, 1U);
  EXPECT_EQ(builder.syncStats().scans_uncovered, 0U);

  const auto expected = test::deskew(scan, imu, 0.5);
  expectSameCloud(clouds[0], expected->points);
}

TEST(DenseCloudBuilder, AnImuExtrinsicRotatesTheGyroBeforeTheDeskew) {
  // Roll 90 degrees: a z gyro reads as -y in the LiDAR frame, so the deskew
  // must turn the points about y, not about z.
  mslam::DenseCloudParameters parameters = noFilters();
  parameters.with_imu = true;
  parameters.deskew = true;
  parameters.points_per_second = 2;
  parameters.imu_acceleration_scale = 1.0;
  parameters.imu_extrinsic =
      mslam::ImuExtrinsic{{0.0, 0.0, 0.0}, {M_PI / 2.0, 0.0, 0.0}};
  const auto trajectory = makeTrajectory({{0, 0.0}});
  const auto scan =
      makeScan(0, {makePoint(1, 0, 0), makePoint(1, 0, 0), makePoint(1, 0, 0)});
  std::vector<msensor::IMUData> imu;
  for (std::uint64_t t = 0; t <= 1'500'000'000ULL; t += 250'000'000ULL) {
    imu.push_back(makeImu(t, 0, 0, 1.0F));
  }

  std::vector<PointCloud> clouds;
  mslam::DenseCloudBuilder builder(
      parameters, trajectory,
      [&](const PointCloud &cloud) { clouds.push_back(cloud); }, nullptr);
  builder.pushScan(scan);
  for (const auto &sample : imu) {
    builder.pushImu(sample);
  }
  ASSERT_EQ(clouds.size(), 1U);

  mslam::ImuToLidar converter(*parameters.imu_extrinsic, 1.0);
  std::vector<msensor::IMUData> rotated;
  for (const auto &sample : imu) {
    rotated.push_back(converter.convert(sample));
  }
  const auto expected = test::deskew(scan, rotated, 0.5);
  expectSameCloud(clouds[0], expected->points);

  // Not vacuous: the unrotated gyro gives a different cloud.
  const auto unrotated = test::deskew(scan, imu, 0.5);
  ASSERT_EQ(clouds[0].size(), unrotated->points.size());
  double largest_difference = 0.0;
  for (std::size_t i = 0; i < clouds[0].size(); ++i) {
    const auto &a = clouds[0][i];
    const auto &b = unrotated->points[i];
    largest_difference =
        std::max(largest_difference, std::sqrt(std::pow(double(a.x) - b.x, 2) +
                                               std::pow(double(a.y) - b.y, 2) +
                                               std::pow(double(a.z) - b.z, 2)));
  }
  EXPECT_GT(largest_difference, 1e-2);
}

TEST(DenseCloudBuilder, FinishProcessesTheScansTheImuNeverCovered) {
  mslam::DenseCloudParameters parameters = noFilters();
  parameters.with_imu = true;
  parameters.deskew = true;
  parameters.points_per_second = 2;
  const auto trajectory = makeTrajectory({{0, 0.0}});
  std::vector<PointCloud> clouds;
  mslam::DenseCloudBuilder builder(
      parameters, trajectory,
      [&](const PointCloud &cloud) { clouds.push_back(cloud); }, nullptr);
  builder.pushScan(makeScan(
      0, {makePoint(1, 0, 0), makePoint(1, 0, 0), makePoint(1, 0, 0)}));
  EXPECT_TRUE(clouds.empty());
  builder.finish();
  ASSERT_EQ(clouds.size(), 1U);
  EXPECT_EQ(builder.stats().scans_deskewed, 0U); // no samples: as recorded
  EXPECT_EQ(builder.syncStats().scans_uncovered, 1U);
}

TEST(DenseCloudBuilder, RejectsEveryZero) {
  const auto trajectory = makeTrajectory({});
  auto parameters = noFilters();
  parameters.every = 0;
  EXPECT_THROW(mslam::DenseCloudBuilder(
                   parameters, trajectory, [](const PointCloud &) {}, nullptr),
               std::invalid_argument);
}

// --- end to end: recording + trajectory file -> PLY -------------------------

// Records the scans (and, when given, IMU samples interleaved by timestamp).
void record(const std::filesystem::path &path,
            const std::vector<mslam::Scan> &scans,
            const std::vector<msensor::IMUData> &imu = {}) {
  msensor::ScanRecorder recorder(std::make_shared<msensor::File>());
  recorder.start(path.string());
  std::size_t next_imu = 0;
  for (const auto &scan : scans) {
    while (next_imu < imu.size() &&
           imu[next_imu].header.timestamp <= scan.header.timestamp) {
      recorder.record(imu[next_imu++]);
    }
    recorder.record(scan);
  }
  while (next_imu < imu.size()) {
    recorder.record(imu[next_imu++]);
  }
  recorder.stop();
}

TEST(DenseCloudExport, WritesExactlyTheScansWithAPoseTransformed) {
  TemporaryFiles files;
  const auto recording = files.make(".pbscan");
  const auto trajectory_path = files.make(".csv");
  const auto output = files.make(".ply");

  const std::vector<mslam::Scan> scans = {
      makeScan(1'000, {makePoint(1, 0, 0, 10), makePoint(0, 2, 0, 20)}),
      makeScan(2'000, {makePoint(5, 5, 5, 30)}), // no pose
      makeScan(3'000, {makePoint(0, 0, 1, 40), makePoint(0, 3, 0, 50),
                       makePoint(0.1F, 0, 0, 60)})};
  record(recording, scans);
  {
    std::ofstream csv(trajectory_path);
    csv << "timestamp_ns,x,y,z,roll,pitch,yaw,vx,first_round_mm\n"
           "1000,1.0,2.0,3.0,0.0,0.0,1.5707963267948966,0,\n"
           "3000,-1.0,0.5,0.0,0.1,-0.2,0.3,0,\n"
           "7000,9,9,9,0,0,0,0,\n"; // matches no scan
  }

  mslam::DenseCloudParameters parameters; // no IMU, no deskew
  parameters.min_distance = 0.5F;         // drops (0.1, 0, 0)
  mslam::DenseCloudExportResult result;
  std::uintmax_t bytes = 0;
  {
    mslam::PlyPointCloudWriter writer(output);
    result = mslam::exportDenseCloud(recording,
                                     mslam::loadTrajectoryCsv(trajectory_path),
                                     parameters, writer, nullptr);
    bytes = writer.finish();
  }

  EXPECT_EQ(result.stats.scans, 3U);
  EXPECT_EQ(result.stats.scans_with_pose, 2U);
  EXPECT_EQ(result.stats.scans_used, 2U);
  EXPECT_EQ(result.stats.points_read, 5U);
  EXPECT_EQ(result.stats.points_kept, 4U);
  EXPECT_EQ(result.trajectory_rows, 3U);
  EXPECT_EQ(result.unmatched_rows, 1U);

  PointCloud first = {scans[0].points[0], scans[0].points[1]};
  mslam::transformCloud(
      mslam::toAffine(1.0, 2.0, 3.0, 0.0, 0.0, 1.5707963267948966), first);
  PointCloud second = {scans[2].points[0], scans[2].points[1]};
  mslam::transformCloud(mslam::toAffine(-1.0, 0.5, 0.0, 0.1, -0.2, 0.3),
                        second);
  PointCloud expected = first;
  expected.insert(expected.end(), second.begin(), second.end());

  EXPECT_EQ(std::filesystem::file_size(output), bytes);
  expectSameCloud(mslam::readPlyPointCloud(output), expected);
  // The first scan is a quarter turn about z: (1,0,0) lands on (1, 3, 3).
  EXPECT_NEAR(first[0].x, 1.0F, 1e-6F);
  EXPECT_NEAR(first[0].y, 3.0F, 1e-6F);
  EXPECT_EQ(first[0].intensity, 10.0F);
}

TEST(DenseCloudExport, PairsTheImuSamplesAndDeskewsLikeThePipeline) {
  TemporaryFiles files;
  const auto recording = files.make(".pbscan");
  const auto trajectory_path = files.make(".csv");
  const auto output = files.make(".ply");

  const std::uint64_t second = 1'000'000'000ULL;
  const std::vector<mslam::Scan> scans = {
      makeScan(0, {makePoint(1, 0, 0), makePoint(1, 0, 0), makePoint(1, 0, 0)}),
      makeScan(2 * second,
               {makePoint(0, 1, 0), makePoint(0, 1, 0), makePoint(0, 1, 0)})};
  std::vector<msensor::IMUData> imu;
  for (std::uint64_t t = 0; t <= 3 * second; t += second / 4) {
    imu.push_back(makeImu(t, 0, 0, 1.0F));
  }
  record(recording, scans, imu);
  {
    std::ofstream csv(trajectory_path);
    csv << "timestamp_ns,x,y,z,roll,pitch,yaw\n"
           "0,0,0,0,0,0,0\n"
           "2000000000,1,2,3,0,0,0\n";
  }

  mslam::DenseCloudParameters parameters;
  parameters.min_distance = -1.0F;
  parameters.with_imu = true;
  parameters.deskew = true;
  parameters.points_per_second = 2;
  mslam::DenseCloudExportResult result;
  {
    mslam::PlyPointCloudWriter writer(output);
    result = mslam::exportDenseCloud(recording,
                                     mslam::loadTrajectoryCsv(trajectory_path),
                                     parameters, writer, nullptr);
    writer.finish();
  }
  EXPECT_EQ(result.stats.scans_used, 2U);
  EXPECT_EQ(result.stats.scans_deskewed, 2U);
  EXPECT_EQ(result.sync.scans, 2U);
  EXPECT_EQ(result.sync.scans_uncovered, 0U);

  PointCloud expected = test::deskew(scans[0], imu, 0.5)->points;
  auto later = test::deskew(scans[1], imu, 0.5)->points;
  mslam::transformCloud(mslam::toAffine(1, 2, 3, 0, 0, 0), later);
  expected.insert(expected.end(), later.begin(), later.end());
  expectSameCloud(mslam::readPlyPointCloud(output), expected);
  // Deskewing did something: the first point of the first scan is not (1,0,0).
  EXPECT_NE(expected[0].y, 0.0F);
}

// --- TUM trajectories, matching, translation deskew -------------------------

// `<seconds>.<9 digits>` from integer nanoseconds, as the TUM writer does.
std::string tumTime(std::uint64_t ns) {
  char text[40];
  std::snprintf(text, sizeof(text), "%llu.%09llu",
                static_cast<unsigned long long>(ns / 1'000'000'000ULL),
                static_cast<unsigned long long>(ns % 1'000'000'000ULL));
  return text;
}

std::string tumRow(std::uint64_t ns, double x, double y, double z,
                   double qw = 1.0, double qx = 0.0, double qy = 0.0,
                   double qz = 0.0) {
  std::ostringstream row;
  row.precision(12);
  row << tumTime(ns) << ' ' << x << ' ' << y << ' ' << z << ' ' << qx << ' '
      << qy << ' ' << qz << ' ' << qw << '\n';
  return row.str();
}

mslam::Trajectory parseAny(const std::string &text) {
  std::istringstream input(text);
  return mslam::parseTrajectory(input, "traj");
}

TEST(TrajectoryFormats, TheCsvIsToldByItsHeaderAndKeepsItsMeaning) {
  const auto trajectory =
      parseAny("\xEF\xBB\xBFtimestamp_ns,x,y,z,roll,pitch,yaw\n"
               "100,1,2,3,0.1,0.2,0.3\n");
  ASSERT_EQ(trajectory.size(), 1U);
  EXPECT_EQ(trajectory.stamp(), mslam::TrajectoryStamp::ScanStart);
  EXPECT_EQ(trajectory.deskewMode(), std::nullopt);
  EXPECT_TRUE(trajectory.row(0).pose().isApprox(
      mslam::toAffine(1, 2, 3, 0.1, 0.2, 0.3), 0.0));
}

TEST(TrajectoryFormats, TumIsToldByContentAndKeepsTheRotationExactly) {
  // 90 degrees about z, stamped with a nanosecond that a double would lose.
  const double h = std::sqrt(0.5);
  const auto trajectory =
      parseAny("# TUM trajectory written by mslam\n"
               "# deskew = translation: rotation and translation (...)\n" +
               tumRow(1'764'000'000'123'456'789ULL, 1, 2, 3, h, 0, 0, h) +
               tumRow(1'764'000'000'223'456'789ULL, 4, 5, 6));
  ASSERT_EQ(trajectory.size(), 2U);
  EXPECT_EQ(trajectory.stamp(), mslam::TrajectoryStamp::ScanEnd);
  EXPECT_EQ(trajectory.deskewMode(), mslam::DeskewMode::Translation);
  EXPECT_EQ(trajectory.row(0).timestamp_ns, 1'764'000'000'123'456'789ULL);
  const auto pose = trajectory.row(0).pose();
  EXPECT_NEAR((pose.translation() - Eigen::Vector3d(1, 2, 3)).norm(), 0.0,
              1e-12);
  EXPECT_NEAR(
      (pose.linear() * Eigen::Vector3d::UnitX() - Eigen::Vector3d::UnitY())
          .norm(),
      0.0, 1e-9);
  EXPECT_TRUE(trajectory.row(1).pose().linear().isApprox(
      Eigen::Matrix3d::Identity(), 1e-12));
}

TEST(TrajectoryFormats, TheDeskewModeIsTheTokenOfTheHeaderLine) {
  EXPECT_EQ(parseAny("# deskew = rotation-only: only the rotation\n" +
                     tumRow(1, 0, 0, 0))
                .deskewMode(),
            mslam::DeskewMode::RotationOnly);
  EXPECT_EQ(parseAny("# deskew = off\n" + tumRow(1, 0, 0, 0)).deskewMode(),
            mslam::DeskewMode::Off);
  EXPECT_EQ(parseAny(tumRow(1, 0, 0, 0)).deskewMode(),
            std::nullopt); // another tool
}

TEST(TrajectoryFormats, ATumFileWithoutRowsIsEmptyAndABadOneNamesTheLine) {
  EXPECT_EQ(parseAny("# only a header\n").size(), 0U);
  try {
    parseAny("# h\n1.0 0 0 0 0 0 0 1\n0.5 0 0 0 0 0 0 1\n");
    FAIL() << "decreasing stamps were accepted";
  } catch (const std::runtime_error &error) {
    EXPECT_NE(std::string(error.what()).find("traj:3"), std::string::npos)
        << error.what();
  }
}

TEST(TrajectoryFormats, LoadTrajectoryReadsBothFilesAndRejectsAMissingOne) {
  TemporaryFiles files;
  const auto csv = files.make(".csv");
  const auto tum = files.make(".tum");
  std::ofstream(csv) << "timestamp_ns,x,y,z,roll,pitch,yaw\n5,0,0,0,0,0,0\n";
  std::ofstream(tum) << tumRow(7, 0, 0, 0);
  EXPECT_EQ(mslam::loadTrajectory(csv).stamp(),
            mslam::TrajectoryStamp::ScanStart);
  EXPECT_EQ(mslam::loadTrajectory(tum).stamp(),
            mslam::TrajectoryStamp::ScanEnd);
  EXPECT_THROW(mslam::loadTrajectory(files.make(".none")), std::runtime_error);
}

TEST(TrajectoryFormats, TheModeWarningCoversEveryPairOfModes) {
  const auto tum = [](const std::string &mode) {
    return parseAny("# deskew = " + mode + ": ...\n" + tumRow(1, 0, 0, 0));
  };
  const std::vector<std::string> modes{"translation", "rotation-only", "off"};
  const std::map<std::string, std::string> option{
      {"translation", "--deskew-translation on"},
      {"rotation-only", "--deskew-translation off"},
      {"off", "--no-deskew"}};
  for (const auto &made : modes) {
    for (const auto &built : modes) {
      const auto warning = mslam::trajectoryModeWarning(
          tum(made), mslam::parseDeskewMode(built).value());
      if (made == built) {
        EXPECT_FALSE(warning)
            << made << " against " << built << ": " << warning.value_or("");
        continue;
      }
      ASSERT_TRUE(warning.has_value()) << made << " against " << built;
      const auto &text = *warning;
      EXPECT_EQ(text.find('\n'), std::string::npos) << text;
      // Both modes are named, and the advice is the trajectory's option.
      EXPECT_NE(text.find("deskew = " + made), std::string::npos) << text;
      EXPECT_NE(text.find("deskew = " + built), std::string::npos) << text;
      EXPECT_NE(text.find(option.at(made)), std::string::npos) << text;
      if (built == "off") {
        // The dense cloud is off because of --no-deskew: say to drop it, and
        // never advise it together with --deskew-translation.
        EXPECT_NE(text.find("leave out --no-deskew and use " + option.at(made)),
                  std::string::npos)
            << text;
      } else {
        EXPECT_EQ(text.find("leave out"), std::string::npos) << text;
      }
      if (made != "off") {
        // The other option of the advice is not suggested as well.
        EXPECT_EQ(text.find("use --no-deskew"), std::string::npos) << text;
      }
    }
  }
}

TEST(TrajectoryFormats, TheModeWarningIsSilentWithoutAKnownToken) {
  // No statement in the file: nothing to compare with.
  for (const auto built :
       {mslam::DeskewMode::Translation, mslam::DeskewMode::RotationOnly,
        mslam::DeskewMode::Off}) {
    EXPECT_FALSE(
        mslam::trajectoryModeWarning(parseAny(tumRow(1, 0, 0, 0)), built));
    EXPECT_FALSE(mslam::trajectoryModeWarning(
        parseAny("timestamp_ns,x,y,z,roll,pitch,yaw\n"), built));
    // A token this version does not know.
    EXPECT_FALSE(mslam::trajectoryModeWarning(
        parseAny("# deskew = spline: ...\n" + tumRow(1, 0, 0, 0)), built));
  }
}

TEST(DenseCloudParametersTest, TheDeskewModeIsTheOneTheTumHeaderWouldSay) {
  mslam::DenseCloudParameters parameters;
  parameters.with_imu = true;
  parameters.points_per_second = 1000;
  parameters.deskew = true;
  EXPECT_EQ(parameters.deskewMode(), mslam::DeskewMode::RotationOnly);
  parameters.deskew_translation = true;
  EXPECT_EQ(parameters.deskewMode(), mslam::DeskewMode::Translation);

  auto no_imu = parameters;
  no_imu.with_imu = false;
  EXPECT_EQ(no_imu.deskewMode(), mslam::DeskewMode::Off);
  auto no_rate = parameters;
  no_rate.points_per_second = 0;
  EXPECT_EQ(no_rate.deskewMode(), mslam::DeskewMode::Off);
  auto no_deskew = parameters;
  no_deskew.deskew = false;
  EXPECT_EQ(no_deskew.deskewMode(),
            mslam::DeskewMode::Off); // translation needs deskew
  auto rotation_only = parameters;
  rotation_only.deskew_translation = false;
  EXPECT_EQ(rotation_only.deskewMode(), mslam::DeskewMode::RotationOnly);
  EXPECT_EQ(mslam::DenseCloudParameters{}.deskewMode(), mslam::DeskewMode::Off);
}

TEST(Trajectory, FindNearestTakesTheClosestUnusedRowWithinTheTolerance) {
  const auto trajectory =
      makeTrajectory({{100, 0}, {200, 0}, {210, 0}, {400, 0}});
  const std::vector<char> none(4, 0);
  EXPECT_EQ(trajectory.findNearest(205, 10, none),
            std::optional<std::size_t>(1));
  EXPECT_EQ(trajectory.findNearest(207, 10, none),
            std::optional<std::size_t>(2));
  EXPECT_EQ(trajectory.findNearest(150, 10, none), std::nullopt);
  EXPECT_EQ(trajectory.findNearest(0, 99, none), std::nullopt);
  EXPECT_EQ(trajectory.findNearest(0, 100, none),
            std::optional<std::size_t>(0));
  EXPECT_EQ(trajectory.findNearest(1000, 600, none),
            std::optional<std::size_t>(3));
  // Used rows are skipped; the next nearest one within the tolerance is taken.
  std::vector<char> used = {0, 1, 0, 0};
  EXPECT_EQ(trajectory.findNearest(204, 10, used),
            std::optional<std::size_t>(2));
  used = {0, 1, 1, 0};
  EXPECT_EQ(trajectory.findNearest(204, 10, used), std::nullopt);
}

// A recording of 3-point scans at 2 points/s: the scan end is the header + 1 s.
constexpr std::uint64_t kSecond = 1'000'000'000ULL;

mslam::DenseCloudParameters tumParameters() {
  auto parameters = noFilters();
  parameters.points_per_second = 2;
  return parameters;
}

mslam::Scan threePointScan(std::uint64_t header_ns, float x) {
  return makeScan(header_ns, {makePoint(x, 0, 0, 1), makePoint(x, 1, 0, 2),
                              makePoint(x, 2, 0, 3)});
}

TEST(Trajectory, PoseAtInterpolatesBetweenTheTwoRowsAround) {
  mslam::Trajectory trajectory;
  mslam::TrajectoryRow last{.timestamp_ns = 1'100, .x = 2.0, .yaw = 0.4};
  trajectory.add(last); // the rows need not be in order
  trajectory.add({.timestamp_ns = 1'000, .y = 4.0});
  trajectory.add({.timestamp_ns = 1'500});

  const auto quarter = trajectory.poseAt(1'025, 100);
  ASSERT_TRUE(quarter.has_value());
  EXPECT_TRUE(
      quarter->isApprox(mslam::toAffine(0.5, 3.0, 0.0, 0.0, 0.0, 0.1), 1e-12));
  // On a row: that pose, to the last bit, whatever the gap.
  ASSERT_TRUE(trajectory.poseAt(1'100, 0).has_value());
  EXPECT_TRUE(trajectory.poseAt(1'100, 0)->isApprox(last.pose(), 0.0));
  EXPECT_TRUE(trajectory.poseAt(1'000, 0).has_value());

  EXPECT_FALSE(trajectory.poseAt(1'025, 99).has_value()); // the gap is 100
  EXPECT_FALSE(trajectory.poseAt(1'200, 399).has_value());
  EXPECT_FALSE(trajectory.poseAt(999, 1'000).has_value());
  EXPECT_FALSE(trajectory.poseAt(1'501, 1'000).has_value());
  EXPECT_FALSE(mslam::Trajectory().poseAt(1, 1).has_value());
}

TEST(DenseCloudBuilderTum,
     MatchesTheScanEndExactlyThenTheNearestRowWithinTheDiff) {
  const auto trajectory = parseAny(
      tumRow(1 * kSecond, 1, 0, 0) +             // scan A: header 0, exact
      tumRow(2 * kSecond + 400'000, 2, 0, 0) +   // scan B: end + 0.4 ms
      tumRow(3 * kSecond + 3'000'000, 3, 0, 0) + // scan C: end + 3 ms: too far
      tumRow(9 * kSecond, 9, 0, 0));             // no scan
  std::vector<PointCloud> clouds;
  mslam::DenseCloudBuilder builder(
      tumParameters(), trajectory,
      [&](const PointCloud &cloud) { clouds.push_back(cloud); }, nullptr);
  builder.pushScan(threePointScan(0, 0.5F));
  builder.pushScan(threePointScan(1 * kSecond, 0.5F));
  builder.pushScan(threePointScan(2 * kSecond, 0.5F));
  builder.finish();

  const auto &stats = builder.stats();
  EXPECT_EQ(stats.scans, 3U);
  EXPECT_EQ(stats.matched_exact, 1U);
  EXPECT_EQ(stats.matched_near, 1U);
  EXPECT_EQ(stats.scans_with_pose, 2U);
  EXPECT_EQ(builder.unmatchedRows(), 2U);
  ASSERT_EQ(clouds.size(), 2U);
  EXPECT_EQ(clouds[0][0].x, 1.5F); // moved by the pose of the row it matched
  EXPECT_EQ(clouds[1][0].x, 2.5F);
}

TEST(DenseCloudBuilderTum, ARowServesOneScanOnly) {
  // Two scans whose ends are 0.3 ms apart: both are within the tolerance of the
  // single row, only the first (the exact one) gets it.
  const auto trajectory = parseAny(tumRow(1 * kSecond, 5, 0, 0));
  mslam::DenseCloudBuilder builder(
      tumParameters(), trajectory, [](const PointCloud &) {}, nullptr);
  builder.pushScan(threePointScan(0, 0.5F));
  builder.pushScan(threePointScan(300'000, 0.5F));
  builder.finish();
  EXPECT_EQ(builder.stats().scans_with_pose, 1U);
  EXPECT_EQ(builder.stats().matched_exact, 1U);
  EXPECT_EQ(builder.stats().matched_near, 0U);
  EXPECT_EQ(builder.unmatchedRows(), 0U);
}

TEST(DenseCloudBuilderTum, MaxTimeDiffZeroMeansExactOnly) {
  const auto trajectory = parseAny(tumRow(1 * kSecond + 1, 1, 0, 0));
  auto parameters = tumParameters();
  parameters.max_time_diff_ns = 0;
  mslam::DenseCloudBuilder exact_only(
      parameters, trajectory, [](const PointCloud &) {}, nullptr);
  exact_only.pushScan(threePointScan(0, 0.5F));
  exact_only.finish();
  EXPECT_EQ(exact_only.stats().scans_with_pose, 0U);

  parameters.max_time_diff_ns = 1;
  mslam::DenseCloudBuilder one_ns(
      parameters, trajectory, [](const PointCloud &) {}, nullptr);
  one_ns.pushScan(threePointScan(0, 0.5F));
  one_ns.finish();
  EXPECT_EQ(one_ns.stats().matched_near, 1U);
}

TEST(DenseCloudBuilderTum, NeedsPointsPerSecondForTheScanEnd) {
  const auto trajectory = parseAny(tumRow(kSecond, 0, 0, 0));
  auto parameters = noFilters();
  parameters.points_per_second = 0;
  EXPECT_THROW(mslam::DenseCloudBuilder(
                   parameters, trajectory, [](const PointCloud &) {}, nullptr),
               std::invalid_argument);
  // The CSV keys by the header and does not need it.
  const auto csv = makeTrajectory({{1, 0}});
  EXPECT_NO_THROW(mslam::DenseCloudBuilder(
      parameters, csv, [](const PointCloud &) {}, nullptr));
}

TEST(DenseCloudExport, ReadsATumFileAndMatchesTheScanEnds) {
  TemporaryFiles files;
  const auto recording = files.make(".pbscan");
  const auto trajectory_path = files.make(".tum");
  const auto output = files.make(".ply");

  const std::vector<mslam::Scan> scans = {threePointScan(10 * kSecond, 1),
                                          threePointScan(11 * kSecond, 2),
                                          threePointScan(12 * kSecond, 3)};
  record(recording, scans);
  std::ofstream(trajectory_path)
      << "# deskew = rotation-only: ...\n"
      << tumRow(11 * kSecond, 1, 0, 0)             // scan 0, exact
      << tumRow(12 * kSecond + 500'000, 0, 2, 0)   // scan 1, 0.5 ms late
      << tumRow(13 * kSecond + 2'000'000, 0, 0, 3) // scan 2: 2 ms, too far
      << tumRow(20 * kSecond, 9, 9, 9);            // no scan

  mslam::DenseCloudExportResult result;
  {
    mslam::PlyPointCloudWriter writer(output);
    result = mslam::exportDenseCloud(recording,
                                     mslam::loadTrajectory(trajectory_path),
                                     tumParameters(), writer, nullptr);
    writer.finish();
  }
  EXPECT_EQ(result.stats.scans, 3U);
  EXPECT_EQ(result.stats.matched_exact, 1U);
  EXPECT_EQ(result.stats.matched_near, 1U);
  EXPECT_EQ(result.trajectory_rows, 4U);
  EXPECT_EQ(result.unmatched_rows, 2U);

  PointCloud expected = scans[0].points;
  mslam::transformCloud(mslam::toAffine(1, 0, 0, 0, 0, 0), expected);
  PointCloud second = scans[1].points;
  mslam::transformCloud(mslam::toAffine(0, 2, 0, 0, 0, 0), second);
  expected.insert(expected.end(), second.begin(), second.end());
  expectSameCloud(mslam::readPlyPointCloud(output), expected);
}

// A sensor flying through fixed landmarks at a constant velocity and yaw rate.
// Scan k has 100 points 1 ms apart (a 0.1 s scan, back to back), and point i
// sees landmark (k, i) from the sensor pose of its own time.
struct MovingScene {
  static constexpr unsigned kPointsPerSecond = 1000;
  static constexpr std::size_t kPoints = 100;
  static constexpr std::uint64_t kBase = 5 * kSecond;
  const Eigen::Vector3d velocity{1.0, 0.5, 0.0}; // world, m/s
  const double yaw_rate = 0.5;                   // rad/s about z

  Eigen::Vector3d position(double t) const {
    return Eigen::Vector3d(0.2, -0.1, 0.0) + velocity * t;
  }
  Eigen::Matrix3d rotation(double t) const {
    return Eigen::AngleAxisd(0.3 + yaw_rate * t, Eigen::Vector3d::UnitZ())
        .toRotationMatrix();
  }
  Eigen::Vector3d landmark(std::size_t k, std::size_t i) const {
    const double a = 2.0 * M_PI * static_cast<double>(k * kPoints + i) / 400.0;
    return {4.0 * std::cos(a), 4.0 * std::sin(a), 1.5 * std::sin(3.0 * a)};
  }
  double time(std::size_t k, std::size_t i) const { // s after kBase
    return 0.1 * static_cast<double>(k) + 1e-3 * static_cast<double>(i);
  }
  mslam::Scan scan(std::size_t k) const {
    PointCloud points;
    for (std::size_t i = 0; i < kPoints; ++i) {
      const double t = time(k, i);
      const Eigen::Vector3d p =
          rotation(t).transpose() * (landmark(k, i) - position(t));
      points.push_back(makePoint(static_cast<float>(p.x()),
                                 static_cast<float>(p.y()),
                                 static_cast<float>(p.z())));
    }
    return makeScan(kBase + k * 100'000'000ULL, std::move(points));
  }
  /// The row of scan k: its sensor pose at the last point, stamped there.
  mslam::TrajectoryRow row(std::size_t k) const {
    mslam::TrajectoryRow row;
    row.timestamp_ns =
        kBase + k * 100'000'000ULL + (kPoints - 1) * 1'000'000ULL;
    const double t = time(k, kPoints - 1);
    row.x = position(t).x();
    row.y = position(t).y();
    row.z = position(t).z();
    row.rotation = rotation(t);
    return row;
  }
  std::vector<msensor::IMUData> imu(std::size_t scans) const {
    std::vector<msensor::IMUData> samples;
    for (std::uint64_t t = kBase - 20'000'000ULL;
         t <= kBase + scans * 100'000'000ULL + 100'000'000ULL;
         t += 5'000'000ULL) {
      samples.push_back(makeImu(t, 0, 0, static_cast<float>(yaw_rate)));
    }
    return samples;
  }
  mslam::DenseCloudParameters parameters(bool translation) const {
    mslam::DenseCloudParameters parameters = noFilters();
    parameters.with_imu = true;
    parameters.deskew = true;
    parameters.deskew_translation = translation;
    parameters.points_per_second = kPointsPerSecond;
    return parameters;
  }
};

struct SceneRun {
  std::vector<PointCloud> clouds; // by scan fed, in order
  mslam::DenseCloudStats stats;
  /// The worst distance between an emitted point and its landmark, per scan.
  std::vector<double> worst_error;
};

// Runs the builder over scans `fed` with the rows `rows` (indices of scan k's
// row), and measures each emitted scan against its landmarks.
SceneRun runScene(const MovingScene &scene, bool translation,
                  const std::vector<std::size_t> &fed,
                  const std::vector<std::size_t> &rows) {
  mslam::Trajectory trajectory;
  trajectory.setStamp(mslam::TrajectoryStamp::ScanEnd);
  for (const auto k : rows) {
    trajectory.add(scene.row(k));
  }
  SceneRun run;
  mslam::DenseCloudBuilder builder(
      scene.parameters(translation), trajectory,
      [&](const PointCloud &cloud) { run.clouds.push_back(cloud); }, nullptr);
  for (const auto &sample : scene.imu(8)) {
    builder.pushImu(sample);
  }
  for (const auto k : fed) {
    builder.pushScan(scene.scan(k));
  }
  builder.finish();
  run.stats = builder.stats();

  // Pair each emitted cloud with the scan it came from (the scans that
  // matched).
  std::size_t next = 0;
  for (const auto k : fed) {
    const bool has_row = std::find(rows.begin(), rows.end(), k) != rows.end();
    if (!has_row) {
      continue;
    }
    const auto &cloud = run.clouds.at(next++);
    EXPECT_EQ(cloud.size(), MovingScene::kPoints);
    double worst = 0.0;
    for (std::size_t i = 0; i < cloud.size(); ++i) {
      const Eigen::Vector3d p(cloud[i].x, cloud[i].y, cloud[i].z);
      worst = std::max(worst, (p - scene.landmark(k, i)).norm());
    }
    run.worst_error.push_back(worst);
  }
  return run;
}

TEST(DenseCloudTranslationDeskew,
     PointsLandOnTheLandmarksWithTheTranslationOn) {
  const MovingScene scene;
  const auto on = runScene(scene, true, {0, 1, 2, 3}, {0, 1, 2, 3});
  ASSERT_EQ(on.worst_error.size(), 4U);
  // Scan 0 has no predecessor row: rotation only, so it keeps v * tau.
  EXPECT_EQ(on.stats.scans_translated, 3U);
  EXPECT_EQ(on.stats.scans_rotation_only, 1U);
  EXPECT_EQ(on.stats.velocity_clamps, 0U);
  EXPECT_EQ(on.stats.scans_deskewed, 4U);
  for (std::size_t k = 1; k < 4; ++k) {
    EXPECT_LT(on.worst_error[k], 1e-4) << "scan " << k;
  }
}

TEST(DenseCloudTranslationDeskew, WithoutItThePointsAreOffByVelocityTimesTau) {
  const MovingScene scene;
  const auto off = runScene(scene, false, {0, 1, 2, 3}, {0, 1, 2, 3});
  ASSERT_EQ(off.worst_error.size(), 4U);
  EXPECT_EQ(off.stats.scans_translated, 0U);
  EXPECT_EQ(off.stats.scans_rotation_only, 0U);
  EXPECT_EQ(off.stats.scans_deskewed, 4U);
  // The first point is 99 ms before the scan end; the rotation is removed, the
  // translation stays.
  const double expected = scene.velocity.norm() * 0.099;
  for (std::size_t k = 0; k < 4; ++k) {
    EXPECT_NEAR(off.worst_error[k], expected, 2e-3) << "scan " << k;
  }
}

TEST(DenseCloudTranslationDeskew, AGapInTheTrajectoryFallsBackToRotationOnly) {
  const MovingScene scene;
  // Scan 2 has no row: scan 3's previous row is scan 1's, two periods away.
  const auto run = runScene(scene, true, {0, 1, 2, 3, 4}, {0, 1, 3, 4});
  ASSERT_EQ(run.worst_error.size(), 4U);
  EXPECT_EQ(run.stats.scans_with_pose, 4U);
  EXPECT_EQ(run.stats.scans_translated, 2U);    // scans 1 and 4
  EXPECT_EQ(run.stats.scans_rotation_only, 2U); // scans 0 and 3
  EXPECT_LT(run.worst_error[1], 1e-4);          // scan 1
  EXPECT_GT(run.worst_error[2], 0.05);          // scan 3: not translated
  EXPECT_LT(run.worst_error[3], 1e-4);          // scan 4
}

TEST(DenseCloudTranslationDeskew,
     ChordMotionNeedsTheImmediatelyPrecedingRowAndGivesTheChordVelocity) {
  const MovingScene scene;
  mslam::Trajectory trajectory;
  trajectory.setStamp(mslam::TrajectoryStamp::ScanEnd);
  trajectory.add(scene.row(1));
  trajectory.add(scene.row(2));
  const double period_ns = 1e8;
  EXPECT_FALSE(mslam::chordMotion(trajectory, 0, period_ns).has_value());
  const auto motion = mslam::chordMotion(trajectory, 1, period_ns);
  ASSERT_TRUE(motion.has_value());
  EXPECT_TRUE(motion->translate);
  EXPECT_EQ(motion->gyro_bias, Eigen::Vector3d::Zero());
  // The chord is the body-frame velocity of a constant-velocity flight.
  const Eigen::Vector3d expected =
      scene.rotation(scene.time(2, 99)).transpose() * scene.velocity;
  EXPECT_NEAR((motion->velocity_end_body - expected).norm(), 0.0, 1e-9);
  // 1.5 periods is the limit.
  EXPECT_TRUE(mslam::chordMotion(trajectory, 1, 0.7e8).has_value());
  EXPECT_FALSE(mslam::chordMotion(trajectory, 1, 0.6e8).has_value());
  EXPECT_FALSE(mslam::chordMotion(trajectory, 5, period_ns).has_value());
}

TEST(DenseCloudTranslationDeskew, AFastTrajectoryIsClampedAndCounted) {
  const MovingScene scene;
  mslam::Trajectory trajectory;
  trajectory.setStamp(mslam::TrajectoryStamp::ScanEnd);
  auto first = scene.row(0);
  auto second = scene.row(1);
  second.x = first.x + 30.0; // 300 m/s over the 0.1 s between the rows
  trajectory.add(first);
  trajectory.add(second);
  mslam::DenseCloudBuilder builder(
      scene.parameters(true), trajectory, [](const PointCloud &) {}, nullptr);
  for (const auto &sample : scene.imu(2)) {
    builder.pushImu(sample);
  }
  builder.pushScan(scene.scan(0));
  builder.pushScan(scene.scan(1));
  builder.finish();
  EXPECT_EQ(builder.stats().velocity_clamps, 1U);
  EXPECT_EQ(builder.stats().scans_translated, 1U);
}

// --- misses -----------------------------------------------------------------

TEST(DenseCloudMisses, AreNeverEmittedInAnyModeEvenWithMinDistanceZero) {
  const MovingScene scene;
  // Scan 1 of the scene with every 10th point a miss, and the first a miss.
  auto scan1 = scene.scan(1);
  std::size_t misses = 0;
  for (std::size_t i = 0; i < scan1.points.size(); i += 10) {
    scan1.points[i] = makePoint(0, 0, 0, 0);
    ++misses;
  }
  const auto scan0 = scene.scan(0);

  struct Mode {
    bool deskew, translation;
  };
  for (const Mode mode :
       {Mode{false, false}, Mode{true, false}, Mode{true, true}}) {
    auto parameters = scene.parameters(mode.translation);
    parameters.deskew = mode.deskew;
    parameters.min_distance = 0.0F; // would keep a miss: |p|^2 >= 0
    mslam::Trajectory trajectory;
    trajectory.setStamp(mslam::TrajectoryStamp::ScanEnd);
    trajectory.add(scene.row(0));
    trajectory.add(scene.row(1));
    std::vector<PointCloud> clouds;
    mslam::DenseCloudBuilder builder(
        parameters, trajectory,
        [&](const PointCloud &cloud) { clouds.push_back(cloud); }, nullptr);
    for (const auto &sample : scene.imu(2)) {
      builder.pushImu(sample);
    }
    builder.pushScan(scan0);
    builder.pushScan(scan1);
    builder.finish();

    ASSERT_EQ(clouds.size(), 2U)
        << "deskew " << mode.deskew << " translation " << mode.translation;
    EXPECT_EQ(clouds[0].size(), scan0.points.size());
    EXPECT_EQ(clouds[1].size(), scan1.points.size() - misses);
    // The pose is not the identity, so a miss that got through would show as a
    // point exactly at the sensor position; test the sensor frame instead.
    EXPECT_EQ(builder.stats().points_kept,
              scan0.points.size() + scan1.points.size() - misses);
    for (const auto &cloud : clouds) {
      for (const auto &point : cloud) {
        const Eigen::Vector3d p(point.x, point.y, point.z);
        for (const std::size_t k : {std::size_t{0}, std::size_t{1}}) {
          EXPECT_GT((p - scene.row(k).pose().translation()).norm(), 1e-3);
        }
      }
    }
  }
}

// --- colours ----------------------------------------------------------------

constexpr std::uint64_t k_color_scan_ns = 40; // 5 points, 10 ns apart

mslam::CameraCalibration smallCamera() {
  mslam::CameraCalibration camera;
  camera.width = 32;
  camera.height = 16;
  camera.fx = 16.0;
  camera.fy = 16.0;
  camera.cx = 15.5;
  camera.cy = 7.5;
  return camera;
}

/// One colour all over.
msensor::CameraFrame makeFrame(std::uint64_t stamp_ns, const mslam::Rgb &rgb) {
  msensor::CameraFrame frame;
  frame.header.timestamp = stamp_ns;
  frame.jpeg = mslam::test::encodeJpeg(
      {32, 16, std::vector<mslam::Rgb>(std::size_t{32} * 16, rgb)});
  return frame;
}

/// Two scans of five points, a red frame near the first scan and a blue one
/// near the second. Behind the camera, the first scan sees the voxel that the
/// second one sees in front of it.
struct ColorRecording {
  TemporaryFiles files;
  std::filesystem::path recording = files.make(".pbscan");
  std::filesystem::path output = files.make(".ply");
  mslam::Trajectory trajectory;
  mslam::DenseCloudParameters parameters;

  ColorRecording() {
    trajectory.setStamp(mslam::TrajectoryStamp::ScanEnd);
    trajectory.add({.timestamp_ns = 1'000 + k_color_scan_ns});
    trajectory.add({.timestamp_ns = 2'000 + k_color_scan_ns, .x = -5.0});
    trajectory.add({.timestamp_ns = 3'000, .x = -5.0});
    parameters.points_per_second = 100'000'000;
    msensor::ScanRecorder recorder(std::make_shared<msensor::File>());
    recorder.start(recording.string());
    recorder.record(makeScan(
        1'000, {makePoint(2, 0, 0, 1), makePoint(-2, 0, 0, 2),
                makePoint(3, 0.1F, 0, 3), makePoint(0, 4, 0, 4), Point{}}));
    recorder.record(makeFrame(1'050, {200, 0, 0}));
    recorder.record(
        makeScan(2'000, {makePoint(3, 0, 0, 5), // at x = -2
                         makePoint(-3, 0, 0, 6), Point{}, Point{}, Point{}}));
    recorder.record(makeFrame(2'050, {0, 0, 200}));
    recorder.stop();
  }

  mslam::DenseCloudExportResult write() {
    mslam::PlyPointCloudWriter writer(output, {}, mslam::PlyColors::PerPoint);
    auto result = mslam::exportDenseCloud(recording, trajectory, parameters,
                                          writer, nullptr, smallCamera());
    writer.finish();
    return result;
  }

  /// Intensity (the id of the point) and colour of each row of the output.
  std::vector<std::pair<float, mslam::Rgb>> rows() const {
    const auto header = loaderHeader(output);
    std::ifstream in(output, std::ios::binary);
    in.seekg(static_cast<std::streamoff>(header.body_start));
    std::vector<std::pair<float, mslam::Rgb>> rows;
    char row[sizeof(Point) + 3];
    while (in.read(row, sizeof(row))) {
      auto &[id, color] = rows.emplace_back();
      std::memcpy(&id, row + offsetof(Point, intensity), sizeof(float));
      std::memcpy(&color, row + sizeof(Point), 3);
    }
    return rows;
  }
};

TEST(DenseCloudColor, WritesOnlyThePointsThatAFrameShowsWithItsColor) {
  ColorRecording data;
  const auto result = data.write();
  const auto rows = data.rows();
  ASSERT_EQ(rows.size(), 3U);
  EXPECT_EQ(rows[0].first, 1.0F);
  EXPECT_NEAR(rows[0].second.r, 200, 2);
  EXPECT_NEAR(rows[0].second.b, 0, 2);
  EXPECT_EQ(rows[1].first, 3.0F);
  EXPECT_EQ(rows[2].first, 5.0F);
  EXPECT_NEAR(rows[2].second.r, 0, 2);
  EXPECT_NEAR(rows[2].second.b, 200, 2);

  ASSERT_TRUE(result.color.has_value());
  EXPECT_EQ(result.color->frames, 2U);
  EXPECT_EQ(result.color->frames_used, 2U);
  EXPECT_EQ(result.color->clouds, 2U);
  EXPECT_EQ(result.color->points, 6U); // without the misses
  EXPECT_EQ(result.color->points_colored, 3U);
  EXPECT_EQ(result.stats.points_kept, 3U);
}

TEST(DenseCloudColor, AnUncoloredPointDoesNotTakeTheVoxelOfAColoredOne) {
  ColorRecording data;
  data.parameters.voxel_size = 1.0F;
  const auto result = data.write();
  // Point 2 (behind the camera) and point 5 are both at x = -2.
  const auto rows = data.rows();
  ASSERT_EQ(rows.size(), 3U);
  EXPECT_EQ(rows[2].first, 5.0F);
  EXPECT_EQ(result.stats.points_kept, 3U);

  data.parameters.voxel_size = 10.0F; // points 1 and 3 share a voxel
  EXPECT_EQ(data.write().stats.points_kept, 2U);
}

TEST(DenseCloudColor, WithoutACameraTheFramesAreIgnored) {
  ColorRecording data;
  mslam::PlyPointCloudWriter writer(data.output);
  const auto result = mslam::exportDenseCloud(data.recording, data.trajectory,
                                              data.parameters, writer, nullptr);
  writer.finish();
  EXPECT_FALSE(result.color.has_value());
  EXPECT_EQ(mslam::readPlyPointCloud(data.output).size(), 6U);
}

} // namespace
