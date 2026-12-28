#include "mslam/slam/PbscanIO.hh"
#include "mslam/slam/PlyIO.hh"
#include "mslam/slam/PointCloudIO.hh"

#include "camera.pb.h"
#include "msensor/file/file.hh"
#include "msensor/recorder/scan_recorder.hh"

#include <Eigen/Core>
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>

namespace {

// Unique per process and per call: ctest runs the tests of this binary as
// parallel processes, and a clock reading alone can collide between them.
std::filesystem::path makeTemporaryPlyPath() {
  static std::atomic<unsigned> counter{0};
  const auto timestamp =
      std::chrono::steady_clock::now().time_since_epoch().count();
  return std::filesystem::temp_directory_path() /
         ("mslam_point_cloud_" + std::to_string(::getpid()) + "_" +
          std::to_string(counter++) + "_" + std::to_string(timestamp) + ".ply");
}

TEST(PointCloudIO, ReadsAsciiVerticesAndSkipsFollowingListElements) {
  const auto path = makeTemporaryPlyPath();
  {
    std::ofstream output(path);
    output << "ply\n"
              "format ascii 1.0\n"
              "element vertex 2\n"
              "property float x\n"
              "property float y\n"
              "property float z\n"
              "property float intensity\n"
              "element face 1\n"
              "property list uchar int vertex_indices\n"
              "end_header\n"
              "1 2 3 4\n"
              "-1.5 0 8 9\n"
              "3 0 1 2\n";
  }

  const auto cloud = mslam::readPlyPointCloud(path);
  std::filesystem::remove(path);

  ASSERT_EQ(cloud.size(), 2U);
  EXPECT_FLOAT_EQ(cloud[0].x, 1.0F);
  EXPECT_FLOAT_EQ(cloud[0].intensity, 4.0F);
  EXPECT_FLOAT_EQ(cloud[1].x, -1.5F);
  EXPECT_FLOAT_EQ(cloud[1].z, 8.0F);
  EXPECT_FLOAT_EQ(cloud[1].intensity, 9.0F);
}

std::string readFile(const std::filesystem::path &path) {
  std::ifstream in(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

const std::string kHeader10 =
    "ply\nformat binary_little_endian 1.0\nelement vertex ";
const std::string kHeaderProps =
    "\nproperty float x\nproperty float y\nproperty float z\n"
    "property float intensity\nend_header\n";

mslam::PointCloud makeCloud(std::size_t n, float base) {
  mslam::PointCloud cloud(n);
  for (std::size_t i = 0; i < n; ++i) {
    const auto f = static_cast<float>(i);
    cloud[i] = {base + f * 0.1F, -base - f * 1.0e-7F, 1.0F / (f + 3.0F),
                f * 2.5F};
  }
  return cloud;
}

TEST(PointCloudIOWrite, WritesHeaderExactSizeAndRoundTripsBitForBit) {
  const auto path = makeTemporaryPlyPath();
  const auto cloud = makeCloud(5, 1.5F);
  const auto written = mslam::writePlyPointCloud(path, cloud);
  const std::string bytes = readFile(path);
  std::filesystem::remove(path);

  const std::string header = kHeader10 + "5" + kHeaderProps;
  ASSERT_EQ(bytes.compare(0, header.size(), header), 0);
  EXPECT_EQ(bytes.size(), header.size() + 5 * 16);
  EXPECT_EQ(written, bytes.size());
  EXPECT_EQ(mslam::plyFileSize(5), bytes.size());
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    float row[4];
    std::memcpy(row, bytes.data() + header.size() + i * 16, 16);
    EXPECT_EQ(std::memcmp(row, &cloud[i], 16), 0) << "point " << i;
  }
}

TEST(PointCloudIOWrite, ConcatenatesChunksInOrder) {
  const std::vector<mslam::PointCloud> chunks = {
      makeCloud(3, 1.0F), {}, makeCloud(2, 7.0F)};
  std::ostringstream out;
  const auto written = mslam::writePlyPointCloud(out, chunks);
  const std::string bytes = out.str();
  const std::string header = kHeader10 + "5" + kHeaderProps;
  ASSERT_EQ(bytes.size(), header.size() + 5 * 16);
  EXPECT_EQ(written, bytes.size());
  EXPECT_EQ(bytes.compare(0, header.size(), header), 0);
  EXPECT_EQ(std::memcmp(bytes.data() + header.size(), chunks[0].data(), 48), 0);
  EXPECT_EQ(
      std::memcmp(bytes.data() + header.size() + 48, chunks[2].data(), 32), 0);
}

TEST(PointCloudIOWrite, EmptyCloudIsAValidFileWithZeroVertices) {
  const auto path = makeTemporaryPlyPath();
  mslam::writePlyPointCloud(path, {});
  const std::string bytes = readFile(path);
  std::filesystem::remove(path);
  EXPECT_EQ(bytes, kHeader10 + "0" + kHeaderProps);
}

TEST(PointCloudIOWrite, WrittenFileIsReadBackByReadPlyPointCloud) {
  const auto path = makeTemporaryPlyPath();
  const auto cloud = makeCloud(4, -2.0F);
  mslam::writePlyPointCloud(path, cloud);
  const auto read = mslam::readPlyPointCloud(path);
  std::filesystem::remove(path);
  ASSERT_EQ(read.size(), cloud.size());
  EXPECT_EQ(std::memcmp(read.data(), cloud.data(), 16 * cloud.size()), 0);
}

TEST(PointCloudIOWrite, UnwritablePathThrowsInsteadOfCrashing) {
  const auto path = std::filesystem::temp_directory_path() /
                    "mslam_no_such_directory_xyz" / "map.ply";
  EXPECT_THROW(mslam::writePlyPointCloud(path, makeCloud(1, 0.0F)),
               std::runtime_error);
}

// A scan with `count` points; point k of scan `id` is (id, k, id + k, k).
msensor::Scan3DI makeScan(std::uint32_t id, std::size_t count) {
  msensor::Scan3DI scan;
  scan.header = msensor::Header{1'000ULL * id, id};
  for (std::size_t k = 0; k < count; ++k) {
    const auto f = static_cast<float>(k);
    scan.points.push_back(
        {static_cast<float>(id), f, static_cast<float>(id) + f, f});
  }
  return scan;
}

void record(const std::filesystem::path &path,
            const std::vector<msensor::Scan3DI> &scans, bool imu_between) {
  msensor::ScanRecorder recorder(std::make_shared<msensor::File>());
  recorder.start(path.string());
  for (const auto &scan : scans) {
    recorder.record(scan);
    if (imu_between) {
      recorder.record(
          msensor::IMUData{scan.header, 0.0F, 0.0F, 9.81F, 0.1F, 0.2F, 0.3F});
    }
  }
  recorder.stop();
}

std::filesystem::path makeTemporaryPath(const std::string &extension) {
  auto path = makeTemporaryPlyPath();
  path.replace_extension(extension);
  return path;
}

TEST(PointCloudIOPbscan, ConcatenatesTheScansInOrderAndSkipsImuEntries) {
  const auto path = makeTemporaryPath(".pbscan");
  const std::vector<msensor::Scan3DI> scans = {makeScan(1, 3), makeScan(2, 0),
                                               makeScan(3, 4)};
  {
    msensor::ScanRecorder recorder(std::make_shared<msensor::File>());
    recorder.start(path.string());
    recorder.record(
        msensor::IMUData{msensor::Header{1, 0}, 0, 0, 9.81F, 0, 0, 0});
    recorder.record(scans[0]);
    recorder.record(
        msensor::IMUData{msensor::Header{2, 1}, 1, 1, 9.81F, 1, 1, 1});
    recorder.record(scans[1]);
    recorder.record(scans[2]);
    recorder.record(
        msensor::IMUData{msensor::Header{3, 2}, 2, 2, 9.81F, 2, 2, 2});
    recorder.stop();
  }

  const auto cloud = mslam::readPbscanPointCloud(path);
  std::filesystem::remove(path);

  ASSERT_EQ(cloud.size(), 7U);
  std::size_t index = 0;
  for (const auto &scan : scans) {
    for (const auto &point : scan.points) {
      EXPECT_EQ(std::memcmp(&cloud[index], &point, sizeof(point)), 0)
          << "point " << index;
      ++index;
    }
  }
}

TEST(PointCloudIOPbscan, ReplayHandsOutTheUsableCameraFramesOnRequest) {
  const auto path = std::filesystem::temp_directory_path() /
                    ("mslam_frames_" + std::to_string(::getpid()) + ".pbscan");
  {
    msensor::ScanRecorder recorder(std::make_shared<msensor::File>());
    recorder.start(path.string());
    const auto camera = [&recorder](std::uint64_t stamp,
                                    sensors::CameraEncoding encoding,
                                    const char *bytes) {
      sensors::CameraStreamReply frame;
      frame.mutable_header()->set_timestamp(stamp);
      frame.mutable_header()->set_sequence_number(
          static_cast<std::uint32_t>(stamp + 1));
      frame.set_encoding(encoding);
      frame.set_image_data(bytes);
      recorder.record(frame);
    };
    camera(10, sensors::MJPEG, "one");
    camera(20, sensors::RGB8, "raw");
    camera(30, sensors::MJPEG, "");
    recorder.record(makeScan(1, 3));
    camera(40, sensors::MJPEG, "two");
  }
  std::vector<msensor::CameraFrame> frames;
  std::size_t scans = 0;
  const auto on_imu = [](const msensor::IMUData &) {};
  const auto on_scan = [&scans](mslam::Scan &&) { ++scans; };
  mslam::replayRecording(path, on_imu, on_scan,
                         [&frames](msensor::CameraFrame &&frame) {
                           frames.push_back(std::move(frame));
                         });
  ASSERT_EQ(frames.size(), 2U);
  EXPECT_EQ(frames[0].header.timestamp, 10U);
  EXPECT_EQ(frames[0].header.sequence_number, 11U);
  EXPECT_EQ(frames[1].header.timestamp, 40U);
  EXPECT_EQ(std::string(frames[1].jpeg.begin(), frames[1].jpeg.end()), "two");
  mslam::replayRecording(path, on_imu, on_scan);
  EXPECT_EQ(scans, 2U);
  std::filesystem::remove(path);
}

TEST(PointCloudIOPbscan, AnEmptyRecordingIsAnEmptyCloud) {
  const auto path = makeTemporaryPath(".pbscan");
  record(path, {}, false);
  const auto cloud = mslam::readPbscanPointCloud(path);
  std::filesystem::remove(path);
  EXPECT_TRUE(cloud.empty());
}

TEST(PointCloudIOPbscan, AMissingFileThrows) {
  EXPECT_THROW(mslam::readPbscanPointCloud(makeTemporaryPath(".pbscan")),
               std::runtime_error);
}

// Scan `id` with the points (1,0,0), (0,0,0) (a miss), (0.5,0,0), (0,3,4) and
// (0,0,0) again, so that a minimum distance of 1 keeps only (0,3,4).
msensor::Scan3DI makeScanWithMisses(std::uint32_t id) {
  msensor::Scan3DI scan;
  scan.header = msensor::Header{1'000ULL * id, id};
  scan.points = {{1.0F, 0.0F, 0.0F, 10.0F},
                 {0.0F, 0.0F, 0.0F, 0.0F},
                 {0.5F, 0.0F, 0.0F, 11.0F},
                 {0.0F, 3.0F, 4.0F, 12.0F},
                 {0.0F, 0.0F, 0.0F, 0.0F}};
  return scan;
}

TEST(PointCloudIOPbscanFirstScans, ReadsOnlyTheFirstScansInOrder) {
  const auto path = makeTemporaryPath(".pbscan");
  record(path, {makeScan(1, 3), makeScan(2, 2), makeScan(3, 4)}, true);
  const auto cloud = mslam::readPbscanFirstScans(path, 2, -1.0F);
  std::filesystem::remove(path);

  // Scan 1 point 0 is (1, 0, 1) and scan 2 point 0 is (2, 0, 2): none is a
  // miss.
  ASSERT_EQ(cloud.size(), 5U);
  EXPECT_EQ(cloud[0].x, 1.0F);
  EXPECT_EQ(cloud[2].x, 1.0F);
  EXPECT_EQ(cloud[3].x, 2.0F);
  EXPECT_EQ(cloud[4].x, 2.0F);
}

TEST(PointCloudIOPbscanFirstScans, StopsReadingAfterTheLastWantedScan) {
  const auto path = makeTemporaryPath(".pbscan");
  record(path, {makeScan(1, 3), makeScan(2, 2), makeScan(3, 4)}, false);
  // Cut the file inside scan 3: reading all of it fails (the player rejects
  // the truncated entry), while the first two scans never reach it.
  std::filesystem::resize_file(path, std::filesystem::file_size(path) - 5);
  EXPECT_THROW(mslam::readPbscanPointCloud(path), std::runtime_error);
  const auto cloud = mslam::readPbscanFirstScans(path, 2, -1.0F);
  EXPECT_EQ(cloud.size(), 5U);
  EXPECT_THROW(mslam::readPbscanFirstScans(path, 3, -1.0F), std::runtime_error);
  std::filesystem::remove(path);
}

TEST(PointCloudIOPbscanFirstScans, DropsTheMissesButKeepsNearPointsByDefault) {
  const auto path = makeTemporaryPath(".pbscan");
  record(path, {makeScanWithMisses(1), makeScanWithMisses(2)}, true);
  const auto all = mslam::readPbscanFirstScans(path, 2, -1.0F);
  const auto zero = mslam::readPbscanFirstScans(path, 2, 0.0F);
  std::filesystem::remove(path);

  ASSERT_EQ(all.size(), 6U);
  EXPECT_EQ(zero.size(), 6U);
  EXPECT_EQ(all[0].intensity, 10.0F);
  EXPECT_EQ(all[1].intensity, 11.0F);
  EXPECT_EQ(all[2].intensity, 12.0F);
  EXPECT_EQ(all[3].intensity, 10.0F);
}

TEST(PointCloudIOPbscanFirstScans,
     MinDistanceDropsClosePointsAndKeepsTheBoundary) {
  const auto path = makeTemporaryPath(".pbscan");
  record(path, {makeScanWithMisses(1)}, false);
  const auto at_one = mslam::readPbscanFirstScans(path, 1, 1.0F);
  const auto at_five = mslam::readPbscanFirstScans(path, 1, 5.0F);
  const auto beyond = mslam::readPbscanFirstScans(path, 1, 5.5F);
  std::filesystem::remove(path);

  // (1,0,0) is exactly at the boundary and stays: the test is >=.
  ASSERT_EQ(at_one.size(), 2U);
  EXPECT_EQ(at_one[0].intensity, 10.0F);
  EXPECT_EQ(at_one[1].intensity, 12.0F);
  ASSERT_EQ(at_five.size(), 1U);
  EXPECT_EQ(at_five[0].intensity, 12.0F);
  EXPECT_TRUE(beyond.empty());
}

TEST(PointCloudIOPbscanFirstScans, MoreScansThanTheFileHasReadsItAll) {
  const auto path = makeTemporaryPath(".pbscan");
  record(path, {makeScan(1, 3), makeScan(2, 2)}, true);
  const auto cloud = mslam::readPbscanFirstScans(path, 100, -1.0F);
  std::filesystem::remove(path);
  EXPECT_EQ(cloud.size(), 5U);
}

TEST(PointCloudIOPbscanFirstScans, ZeroScansAndMissingFiles) {
  const auto path = makeTemporaryPath(".pbscan");
  record(path, {makeScan(1, 3)}, false);
  EXPECT_TRUE(mslam::readPbscanFirstScans(path, 0, -1.0F).empty());
  std::filesystem::remove(path);
  EXPECT_THROW(mslam::readPbscanFirstScans(path, 1, -1.0F), std::runtime_error);
}

TEST(PointCloudIOPbscanFirstScans, AnEmptyScanCountsAsAScan) {
  const auto path = makeTemporaryPath(".pbscan");
  record(path, {makeScan(1, 0), makeScan(2, 2), makeScan(3, 2)}, false);
  const auto cloud = mslam::readPbscanFirstScans(path, 2, -1.0F);
  std::filesystem::remove(path);
  EXPECT_EQ(cloud.size(), 2U);
}

TEST(PointCloudIOPbscan, ReadPointCloudDispatchesOnTheExtension) {
  const auto ply = makeTemporaryPath(".ply");
  const auto pbscan = makeTemporaryPath(".pbscan");
  mslam::writePlyPointCloud(ply, makeCloud(5, 2.0F));
  record(pbscan, {makeScan(7, 2), makeScan(8, 3)}, true);

  EXPECT_EQ(mslam::readPointCloud(ply).size(), 5U);
  EXPECT_EQ(mslam::readPointCloud(pbscan).size(), 5U);
  std::filesystem::remove(ply);
  std::filesystem::remove(pbscan);
}

TEST(PointCloudIOPbscan, ReadPointCloudRejectsOtherExtensions) {
  const auto path = makeTemporaryPath(".xyz");
  std::ofstream(path) << "1 2 3\n";
  EXPECT_THROW(mslam::readPointCloud(path), std::runtime_error);
  EXPECT_THROW(mslam::readPointCloud("no_extension"), std::runtime_error);
  std::filesystem::remove(path);
}

TEST(PointCloudIOComments, BothWritersPutTheCommentsInTheHeaderAndReadBack) {
  const std::vector<std::string> comments = {"mslam strategy = pose_graph",
                                             "free text with  two  spaces", "",
                                             "element vertex 99"};
  const auto cloud = makeCloud(6, 0.5F);

  const auto whole = makeTemporaryPlyPath();
  const auto whole_size = mslam::writePlyPointCloud(whole, cloud, comments);
  const auto streamed = makeTemporaryPlyPath();
  {
    mslam::PlyPointCloudWriter writer(streamed, comments);
    writer.write(std::span<const mslam::Point>(cloud).first(2));
    writer.write(std::span<const mslam::Point>(cloud).subspan(2));
    // The padded count field: 9 more bytes than the exact one.
    EXPECT_EQ(writer.finish(),
              whole_size + mslam::PlyPointCloudWriter::kCountWidth - 1);
  }

  // The streamed file has its count padded to a fixed width; the vertex data
  // and the comments are what must agree.
  const std::string header_start = "ply\nformat binary_little_endian 1.0\n"
                                   "comment mslam strategy = pose_graph\n"
                                   "comment free text with  two  spaces\n"
                                   "comment \n"
                                   "comment element vertex 99\n"
                                   "element vertex ";
  const std::string whole_bytes = readFile(whole);
  const std::string streamed_bytes = readFile(streamed);
  EXPECT_EQ(whole_bytes.compare(0, header_start.size(), header_start), 0);
  EXPECT_EQ(streamed_bytes.compare(0, header_start.size(), header_start), 0);
  EXPECT_EQ(whole_bytes.size(), whole_size);
  // The count "6" is padded to the writer's fixed field width.
  EXPECT_EQ(streamed_bytes.size(),
            whole_size + mslam::PlyPointCloudWriter::kCountWidth - 1);
  for (const auto &path : {whole, streamed}) {
    const auto file = mslam::readPlyPointCloudWithComments(path);
    EXPECT_EQ(file.comments, comments) << path;
    ASSERT_EQ(file.cloud.size(), cloud.size()) << path;
    EXPECT_EQ(std::memcmp(file.cloud.data(), cloud.data(), 16 * cloud.size()),
              0)
        << path;
    // The reader that ignores comments is unchanged.
    EXPECT_EQ(mslam::readPlyPointCloud(path).size(), cloud.size());
  }
  std::filesystem::remove(whole);
  std::filesystem::remove(streamed);
}

TEST(PointCloudIOComments, PlyFileSizeCountsTheCommentBytes) {
  const std::vector<std::string> comments = {"mslam a = 1", "second"};
  const auto path = makeTemporaryPlyPath();
  const auto written =
      mslam::writePlyPointCloud(path, makeCloud(5, 1.0F), comments);
  const auto actual = std::filesystem::file_size(path);
  std::filesystem::remove(path);
  EXPECT_EQ(mslam::plyFileSize(5, comments), actual);
  EXPECT_EQ(written, actual);
  // "comment " + text + "\n" for each line, and nothing else.
  EXPECT_EQ(mslam::plyFileSize(5, comments),
            mslam::plyFileSize(5) + (8 + 11 + 1) + (8 + 6 + 1));
  // The sizes without comments are the ones from before.
  EXPECT_EQ(mslam::plyFileSize(5),
            (kHeader10 + "5" + kHeaderProps).size() + 80);
}

TEST(PointCloudIOComments, ACommentWithALineEndIsRefusedAndNothingIsWritten) {
  const auto path = makeTemporaryPlyPath();
  for (const std::string bad :
       {std::string("a\nb"), std::string("a\rb"), std::string("\n")}) {
    const std::vector<std::string> comments = {"fine", bad};
    EXPECT_THROW(mslam::writePlyPointCloud(path, makeCloud(1, 0.0F), comments),
                 std::invalid_argument);
    EXPECT_FALSE(std::filesystem::exists(path));
    EXPECT_THROW(mslam::PlyPointCloudWriter(path, comments),
                 std::invalid_argument);
    EXPECT_FALSE(std::filesystem::exists(path));
    EXPECT_THROW(mslam::plyFileSize(1, comments), std::invalid_argument);
    std::ostringstream out;
    EXPECT_THROW(
        mslam::writePlyPointCloud(
            out, std::vector<mslam::PointCloud>{makeCloud(1, 0.0F)}, comments),
        std::invalid_argument);
    EXPECT_TRUE(out.str().empty());
  }
}

TEST(PointCloudIOComments, AFileWithoutCommentsReadsBackWithNone) {
  const auto path = makeTemporaryPlyPath();
  mslam::writePlyPointCloud(path, makeCloud(3, 1.0F));
  const auto file = mslam::readPlyPointCloudWithComments(path);
  std::filesystem::remove(path);
  EXPECT_TRUE(file.comments.empty());
  EXPECT_EQ(file.cloud.size(), 3U);
}

TEST(PointCloudIOComments, AnAsciiFileWithCommentsAndAnObjInfoLineReads) {
  const auto path = makeTemporaryPlyPath();
  {
    std::ofstream output(path);
    output << "ply\r\nformat ascii 1.0\r\ncomment made by hand\r\n"
              "comment\r\nobj_info something\r\nelement vertex 1\r\n"
              "property float x\r\nproperty float y\r\nproperty float z\r\n"
              "end_header\r\n1 2 3\r\n";
  }
  const auto file = mslam::readPlyPointCloudWithComments(path);
  std::filesystem::remove(path);
  ASSERT_EQ(file.cloud.size(), 1U);
  EXPECT_FLOAT_EQ(file.cloud[0].z, 3.0F);
  EXPECT_EQ(file.comments, (std::vector<std::string>{"made by hand", ""}));
}

std::vector<Eigen::Vector3f> makeNormals(std::size_t n) {
  std::vector<Eigen::Vector3f> normals;
  for (std::size_t i = 0; i < n; ++i) {
    const float v = static_cast<float>(i);
    normals.emplace_back(1.0F / (v + 3.0F), -0.0F, -v / 7.0F);
  }
  return normals;
}

bool sameNormalBits(const std::vector<Eigen::Vector3f> &a,
                    const std::vector<Eigen::Vector3f> &b) {
  return a.size() == b.size() &&
         std::memcmp(a.data(), b.data(), a.size() * sizeof(Eigen::Vector3f)) ==
             0;
}

using SharedClouds = std::vector<std::shared_ptr<const mslam::PointCloud>>;

TEST(PointCloudIONormals, TheyRoundTripBitForBitWithTheirHeaderAndSize) {
  const SharedClouds chunks = {
      std::make_shared<const mslam::PointCloud>(makeCloud(3, 1.0F)), nullptr,
      std::make_shared<const mslam::PointCloud>(makeCloud(2, 9.0F))};
  const auto normals = makeNormals(5);
  const auto path = makeTemporaryPlyPath();
  std::uintmax_t bytes = 0;
  {
    std::ofstream out(path, std::ios::binary);
    bytes = mslam::writePlyPointCloud(out, chunks, {}, normals);
  }
  const std::string header =
      kHeader10 + "5" +
      "\nproperty float x\nproperty float y\nproperty float z\n"
      "property float intensity\nproperty float nx\nproperty float ny\n"
      "property float nz\nend_header\n";
  const std::string written = readFile(path);
  EXPECT_EQ(written.substr(0, header.size()), header);
  EXPECT_EQ(written.size(), header.size() + 5 * 28);
  EXPECT_EQ(bytes, written.size());

  const auto file = mslam::readPlyPointCloudWithComments(path);
  std::filesystem::remove(path);
  ASSERT_EQ(file.cloud.size(), 5U);
  EXPECT_EQ(file.cloud[3].x, (*chunks[2])[0].x);
  EXPECT_EQ(file.cloud[3].intensity, (*chunks[2])[0].intensity);
  EXPECT_TRUE(sameNormalBits(file.normals, normals));
}

TEST(PointCloudIONormals, AFileWithoutAllThreeReadsAsNone) {
  const auto path = makeTemporaryPlyPath();
  mslam::writePlyPointCloud(path, makeCloud(3, 1.0F));
  EXPECT_TRUE(mslam::readPlyPointCloudWithComments(path).normals.empty());
  {
    std::ofstream output(path);
    output << "ply\nformat ascii 1.0\nelement vertex 1\n"
              "property float x\nproperty float y\nproperty float z\n"
              "property float nx\nproperty float ny\nend_header\n"
              "1 2 3 0 1\n";
  }
  const auto partial = mslam::readPlyPointCloudWithComments(path);
  EXPECT_EQ(partial.cloud.size(), 1U);
  EXPECT_TRUE(partial.normals.empty());
  {
    std::ofstream output(path);
    output << "ply\nformat ascii 1.0\nelement vertex 1\n"
              "property float x\nproperty float y\nproperty float z\n"
              "property double nz\nproperty float ny\nproperty float nx\n"
              "end_header\n1 2 3 6 5 4\n";
  }
  const auto reordered = mslam::readPlyPointCloudWithComments(path);
  std::filesystem::remove(path);
  ASSERT_EQ(reordered.normals.size(), 1U);
  EXPECT_EQ(reordered.normals[0], Eigen::Vector3f(4.0F, 5.0F, 6.0F));
}

TEST(PointCloudIONormals, AnotherCountThrowsAndWritesNothing) {
  const SharedClouds chunks = {
      std::make_shared<const mslam::PointCloud>(makeCloud(3, 1.0F))};
  for (const std::size_t count : {2U, 4U}) {
    std::ostringstream out;
    EXPECT_THROW(mslam::writePlyPointCloud(out, chunks, {}, makeNormals(count)),
                 std::invalid_argument);
    EXPECT_TRUE(out.str().empty());
  }
}

} // namespace
