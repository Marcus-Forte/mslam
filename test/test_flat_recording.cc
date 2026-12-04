// Round trip and error handling of the flat recording format
// (wasm/FlatRecording.hh).

#include "../wasm/FlatRecording.hh"

#include <gtest/gtest.h>

#include <cstdint>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <vector>

namespace {

using FilePtr = std::unique_ptr<std::FILE, int (*)(std::FILE *)>;

/// An anonymous file holding `bytes`, rewound for reading.
FilePtr fileWith(const std::vector<std::uint8_t> &bytes) {
  FilePtr file(std::tmpfile(), &std::fclose);
  EXPECT_NE(file, nullptr);
  if (!bytes.empty()) {
    EXPECT_EQ(std::fwrite(bytes.data(), 1, bytes.size(), file.get()),
              bytes.size());
  }
  std::rewind(file.get());
  return file;
}

msensor::IMUData sampleImu() {
  msensor::IMUData imu{};
  imu.header = {123456789012ULL, 7};
  imu.ax = 0.1F;
  imu.ay = -0.2F;
  imu.az = 9.8F;
  imu.gx = 0.01F;
  imu.gy = -0.02F;
  imu.gz = 0.03F;
  return imu;
}

msensor::Scan3DI sampleScan() {
  msensor::Scan3DI scan;
  scan.header = {42, 9};
  scan.points = {{1.F, 2.F, 3.F, 50.F}, {-4.F, 5.5F, 0.F, 150.F}};
  return scan;
}

} // namespace

TEST(FlatRecording, RoundTripKeepsEveryField) {
  const auto imu = sampleImu();
  const auto scan = sampleScan();
  std::vector<std::uint8_t> bytes;
  mslam::flat::appendHeader(bytes);
  mslam::flat::appendImu(bytes, imu);
  mslam::flat::appendScan(bytes, scan);
  const auto file = fileWith(bytes);

  mslam::flat::Reader reader(file.get());
  mslam::flat::Record record;
  ASSERT_TRUE(reader.next(record));
  ASSERT_EQ(record.kind, mslam::flat::Kind::Imu);
  EXPECT_EQ(record.imu.header.timestamp, imu.header.timestamp);
  EXPECT_EQ(record.imu.header.sequence_number, imu.header.sequence_number);
  EXPECT_EQ(record.imu.ax, imu.ax);
  EXPECT_EQ(record.imu.ay, imu.ay);
  EXPECT_EQ(record.imu.az, imu.az);
  EXPECT_EQ(record.imu.gx, imu.gx);
  EXPECT_EQ(record.imu.gy, imu.gy);
  EXPECT_EQ(record.imu.gz, imu.gz);

  ASSERT_TRUE(reader.next(record));
  ASSERT_EQ(record.kind, mslam::flat::Kind::Scan);
  EXPECT_EQ(record.scan.header.timestamp, scan.header.timestamp);
  EXPECT_EQ(record.scan.header.sequence_number, scan.header.sequence_number);
  ASSERT_EQ(record.scan.points.size(), scan.points.size());
  for (std::size_t i = 0; i < scan.points.size(); ++i) {
    EXPECT_EQ(record.scan.points[i].x, scan.points[i].x);
    EXPECT_EQ(record.scan.points[i].y, scan.points[i].y);
    EXPECT_EQ(record.scan.points[i].z, scan.points[i].z);
    EXPECT_EQ(record.scan.points[i].intensity, scan.points[i].intensity);
  }

  EXPECT_FALSE(reader.next(record));
}

TEST(FlatRecording, HeaderOnlyIsAnEmptyRecording) {
  std::vector<std::uint8_t> bytes;
  mslam::flat::appendHeader(bytes);
  const auto file = fileWith(bytes);

  mslam::flat::Reader reader(file.get());
  mslam::flat::Record record;
  EXPECT_FALSE(reader.next(record));
}

TEST(FlatRecording, BadMagicIsRejected) {
  const auto file =
      fileWith({'N', 'O', 'P', 'E', 'N', 'O', 'P', 'E', 1, 0, 0, 0});
  EXPECT_THROW({ mslam::flat::Reader reader(file.get()); }, std::runtime_error);
}

TEST(FlatRecording, UnknownVersionIsRejected) {
  std::vector<std::uint8_t> bytes;
  mslam::flat::appendHeader(bytes);
  bytes[8] = 2; // version 2
  const auto file = fileWith(bytes);
  EXPECT_THROW({ mslam::flat::Reader reader(file.get()); }, std::runtime_error);
}

TEST(FlatRecording, TruncatedScanIsRejected) {
  std::vector<std::uint8_t> bytes;
  mslam::flat::appendHeader(bytes);
  mslam::flat::appendScan(bytes, sampleScan());
  bytes.resize(bytes.size() - 4); // cut the last float of the last point
  const auto file = fileWith(bytes);

  mslam::flat::Reader reader(file.get());
  mslam::flat::Record record;
  EXPECT_THROW(reader.next(record), std::runtime_error);
}

TEST(FlatRecording, UnknownRecordKindIsRejected) {
  std::vector<std::uint8_t> bytes;
  mslam::flat::appendHeader(bytes);
  bytes.push_back(9);
  const auto file = fileWith(bytes);

  mslam::flat::Reader reader(file.get());
  mslam::flat::Record record;
  EXPECT_THROW(reader.next(record), std::runtime_error);
}
