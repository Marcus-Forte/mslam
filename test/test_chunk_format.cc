// Quantized chunks (wasm/ChunkFormat.hh): what survives the round trip and what
// is rejected.

#include "ChunkFormat.hh"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace {

msensor::Scan3DI sampleScan() {
  msensor::Scan3DI scan;
  scan.header = {1'000'000'000ULL, 3};
  scan.points = {
      {0.0F, 0.0F, 0.0F, 0.0F},        // a miss stays a miss
      {12.345F, -3.217F, 0.5F, 50.0F}, // ordinary return
      {-20.001F, 7.9996F, -1.2344F, 255.0F},
      {0.0F, 0.0F, 0.0F, 0.0F},
  };
  return scan;
}

} // namespace

TEST(ChunkFormat, RoundTripQuantizesToTheUnitAndKeepsMissesAndIntensity) {
  const auto scan = sampleScan();
  std::vector<std::uint8_t> bytes;
  mslam::chunk::appendChunkHeader(bytes);
  mslam::chunk::QuantStats stats;
  mslam::chunk::appendQuantizedScan(bytes, scan,
                                    mslam::chunk::kDefaultPointUnitUm, stats);

  mslam::chunk::ChunkReader reader(bytes);
  EXPECT_EQ(reader.pointUnitUm(), 2000U);
  mslam::flat::Record record;
  ASSERT_TRUE(reader.next(record));
  ASSERT_EQ(record.kind, mslam::flat::Kind::Scan);
  EXPECT_EQ(record.scan.header.timestamp, scan.header.timestamp);
  EXPECT_EQ(record.scan.header.sequence_number, scan.header.sequence_number);
  ASSERT_EQ(record.scan.points.size(), scan.points.size());
  for (std::size_t i = 0; i < scan.points.size(); ++i) {
    const auto &original = scan.points[i];
    const auto &decoded = record.scan.points[i];
    EXPECT_EQ(decoded.intensity, original.intensity);
    if (original.x == 0.0F && original.y == 0.0F && original.z == 0.0F) {
      EXPECT_EQ(decoded.x, 0.0F);
      EXPECT_EQ(decoded.y, 0.0F);
      EXPECT_EQ(decoded.z, 0.0F);
      continue;
    }
    EXPECT_NEAR(decoded.x, original.x, 0.001F);
    EXPECT_NEAR(decoded.y, original.y, 0.001F);
    EXPECT_NEAR(decoded.z, original.z, 0.001F);
  }
  EXPECT_FALSE(reader.next(record));
  EXPECT_EQ(stats.points, 4U);
  EXPECT_EQ(stats.clamped, 0U);
  EXPECT_EQ(stats.intensity_changed, 0U);
  EXPECT_LE(stats.max_error_m, 0.001 + 1e-9);
}

TEST(ChunkFormat, PointsBeyondTheInt16RangeAreWrittenAsMisses) {
  msensor::Scan3DI scan;
  scan.points = {
      {70.0F, 0.0F, 0.0F, 10.0F},
      {1.0F, 2.0F, 3.0F, 20.0F}}; // Mid360 range, beyond 65.5 m at 2 mm
  std::vector<std::uint8_t> bytes;
  mslam::chunk::appendChunkHeader(bytes);
  mslam::chunk::QuantStats stats;
  mslam::chunk::appendQuantizedScan(bytes, scan,
                                    mslam::chunk::kDefaultPointUnitUm, stats);
  EXPECT_EQ(stats.clamped, 1U);
  EXPECT_EQ(stats.points, 2U);

  mslam::chunk::ChunkReader reader(bytes);
  mslam::flat::Record record;
  ASSERT_TRUE(reader.next(record));
  ASSERT_EQ(record.scan.points.size(), 2U);
  // The out-of-range point is a miss; the other one is kept.
  EXPECT_EQ(record.scan.points[0].x, 0.0F);
  EXPECT_EQ(record.scan.points[0].y, 0.0F);
  EXPECT_EQ(record.scan.points[0].z, 0.0F);
  EXPECT_EQ(record.scan.points[0].intensity, 0.0F);
  EXPECT_NEAR(record.scan.points[1].x, 1.0F, 0.001F);
  EXPECT_EQ(record.scan.points[1].intensity, 20.0F);
}

TEST(ChunkFormat, IntensityOutsideAByteIsRoundedAndCounted) {
  msensor::Scan3DI scan;
  scan.points = {{1.0F, 1.0F, 1.0F, 300.0F}, {1.0F, 1.0F, 1.0F, 12.4F}};
  std::vector<std::uint8_t> bytes;
  mslam::chunk::appendChunkHeader(bytes);
  mslam::chunk::QuantStats stats;
  mslam::chunk::appendQuantizedScan(bytes, scan,
                                    mslam::chunk::kDefaultPointUnitUm, stats);
  EXPECT_EQ(stats.intensity_changed, 2U);

  mslam::chunk::ChunkReader reader(bytes);
  mslam::flat::Record record;
  ASSERT_TRUE(reader.next(record));
  EXPECT_EQ(record.scan.points[0].intensity, 255.0F);
  EXPECT_EQ(record.scan.points[1].intensity, 12.0F);
}

TEST(ChunkFormat, ImuSamplesAreExact) {
  msensor::IMUData imu{};
  imu.header = {42, 5};
  imu.ax = 0.25F;
  imu.gz = -0.5F;
  std::vector<std::uint8_t> bytes;
  mslam::chunk::appendChunkHeader(bytes);
  mslam::chunk::appendImu(bytes, imu);
  mslam::chunk::ChunkReader reader(bytes);
  mslam::flat::Record record;
  ASSERT_TRUE(reader.next(record));
  EXPECT_EQ(record.kind, mslam::flat::Kind::Imu);
  EXPECT_EQ(record.imu.header.timestamp, 42U);
  EXPECT_EQ(record.imu.ax, 0.25F);
  EXPECT_EQ(record.imu.gz, -0.5F);
}

TEST(ChunkFormat, RejectsBadHeaderAndTruncation) {
  EXPECT_THROW(mslam::chunk::ChunkReader(std::vector<std::uint8_t>(16, 0)),
               std::runtime_error);

  std::vector<std::uint8_t> bytes;
  mslam::chunk::appendChunkHeader(bytes);
  mslam::chunk::QuantStats stats;
  mslam::chunk::appendQuantizedScan(bytes, sampleScan(),
                                    mslam::chunk::kDefaultPointUnitUm, stats);
  bytes.resize(bytes.size() - 3);
  mslam::chunk::ChunkReader reader(bytes);
  mslam::flat::Record record;
  EXPECT_THROW(reader.next(record), std::runtime_error);
}
