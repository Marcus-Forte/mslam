#pragma once

// Flat binary form of a msensor recording, for the WebAssembly replay: no
// protobuf at runtime. wasm/pbscan_to_flat.cc writes it (native, reads the
// .pbscan), wasm/replay.cc reads it.
//
//   file   := magic[8] "MSFLAT01", uint32 version (1), record*
//   record := uint8 kind, payload
//   imu    := kind 1: uint64 timestamp_ns, uint32 sequence, float ax ay az gx
//   gy gz scan   := kind 2: uint64 timestamp_ns, uint32 sequence, uint32 count,
//             count x (float x, float y, float z, float intensity)
//
// Records keep the recording's order, so IMU samples and scans interleave as in
// the .pbscan. Little-endian, no padding; the floats are the msensor types bit
// for bit.

#include "msensor/interface/IImu.hh"
#include "msensor/interface/ILidar.hh"

#include <array>
#include <bit>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace mslam::flat {

static_assert(std::endian::native == std::endian::little,
              "the flat recording format is little-endian");
static_assert(sizeof(msensor::Point3I) == 4 * sizeof(float),
              "a point is stored as four consecutive floats");

inline constexpr std::array<char, 8> kMagic{'M', 'S', 'F', 'L',
                                            'A', 'T', '0', '1'};
inline constexpr std::uint32_t kVersion = 1;

enum class Kind : std::uint8_t { Imu = 1, Scan = 2 };

/// One decoded record. Only the member named by `kind` is meaningful.
struct Record {
  Kind kind = Kind::Imu;
  msensor::IMUData imu{};
  msensor::Scan3DI scan{};
};

namespace detail {

template <typename T> void put(std::vector<std::uint8_t> &out, T value) {
  const auto old_size = out.size();
  out.resize(old_size + sizeof(T));
  std::memcpy(out.data() + old_size, &value, sizeof(T));
}

template <typename T> T get(std::FILE *file) {
  T value{};
  if (std::fread(&value, sizeof(T), 1, file) != 1) {
    throw std::runtime_error("flat recording: truncated record");
  }
  return value;
}

} // namespace detail

/// Acquisition timestamp of a decoded record, in nanoseconds.
inline std::uint64_t timestampOf(const Record &record) {
  return record.kind == Kind::Imu ? record.imu.header.timestamp
                                  : record.scan.header.timestamp;
}

/// Appends the file header (magic and version) to `out`.
inline void appendHeader(std::vector<std::uint8_t> &out) {
  out.insert(out.end(), kMagic.begin(), kMagic.end());
  detail::put<std::uint32_t>(out, kVersion);
}

inline void appendImu(std::vector<std::uint8_t> &out,
                      const msensor::IMUData &imu) {
  detail::put<std::uint8_t>(out, static_cast<std::uint8_t>(Kind::Imu));
  detail::put<std::uint64_t>(out, imu.header.timestamp);
  detail::put<std::uint32_t>(out, imu.header.sequence_number);
  for (const float value : {imu.ax, imu.ay, imu.az, imu.gx, imu.gy, imu.gz}) {
    detail::put<float>(out, value);
  }
}

inline void appendScan(std::vector<std::uint8_t> &out,
                       const msensor::Scan3DI &scan) {
  detail::put<std::uint8_t>(out, static_cast<std::uint8_t>(Kind::Scan));
  detail::put<std::uint64_t>(out, scan.header.timestamp);
  detail::put<std::uint32_t>(out, scan.header.sequence_number);
  detail::put<std::uint32_t>(out,
                             static_cast<std::uint32_t>(scan.points.size()));
  const auto old_size = out.size();
  const auto bytes = scan.points.size() * sizeof(msensor::Point3I);
  out.resize(old_size + bytes);
  if (bytes > 0) {
    std::memcpy(out.data() + old_size, scan.points.data(), bytes);
  }
}

/// Reads the header on construction and then one record per next() call.
class Reader {
public:
  /// `file` stays owned by the caller. Throws std::runtime_error on a bad
  /// header.
  explicit Reader(std::FILE *file) : file_(file) {
    std::array<char, 8> magic{};
    if (std::fread(magic.data(), 1, magic.size(), file_) != magic.size() ||
        magic != kMagic) {
      throw std::runtime_error("not a flat recording (bad magic)");
    }
    if (detail::get<std::uint32_t>(file_) != kVersion) {
      throw std::runtime_error("unsupported flat recording version");
    }
  }

  /// Decodes the next record into `out`, reusing its point storage. Returns
  /// false at the end of the file. Throws std::runtime_error on a truncated or
  /// unknown record.
  bool next(Record &out) {
    std::uint8_t kind = 0;
    if (std::fread(&kind, 1, 1, file_) != 1) {
      return false;
    }
    switch (static_cast<Kind>(kind)) {
    case Kind::Imu:
      out.kind = Kind::Imu;
      out.imu.header.timestamp = detail::get<std::uint64_t>(file_);
      out.imu.header.sequence_number = detail::get<std::uint32_t>(file_);
      out.imu.ax = detail::get<float>(file_);
      out.imu.ay = detail::get<float>(file_);
      out.imu.az = detail::get<float>(file_);
      out.imu.gx = detail::get<float>(file_);
      out.imu.gy = detail::get<float>(file_);
      out.imu.gz = detail::get<float>(file_);
      return true;
    case Kind::Scan: {
      out.kind = Kind::Scan;
      out.scan.header.timestamp = detail::get<std::uint64_t>(file_);
      out.scan.header.sequence_number = detail::get<std::uint32_t>(file_);
      const auto count = detail::get<std::uint32_t>(file_);
      out.scan.points.resize(count);
      if (std::fread(out.scan.points.data(), sizeof(msensor::Point3I), count,
                     file_) != count) {
        throw std::runtime_error("flat recording: truncated scan");
      }
      return true;
    }
    }
    throw std::runtime_error("flat recording: unknown record kind " +
                             std::to_string(kind));
  }

private:
  std::FILE *file_;
};

} // namespace mslam::flat
