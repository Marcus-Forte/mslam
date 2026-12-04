#pragma once

// Chunked, quantized form of a msensor recording, for streaming into the
// browser. A chunk is self-contained (its own header, timestamps absolute) and
// holds the records of about five seconds of the recording, in recording order,
// so IMU samples and scans interleave as in the .pbscan.
//
//   chunk  := magic[8] "MSCHUNK1", uint32 version (1), uint32 point_unit_um,
//   record* record := uint8 kind (1 IMU, 2 scan), payload imu    := uint64
//   timestamp_ns, uint32 sequence, float ax ay az gx gy gz   (as
//   FlatRecording.hh) scan   := uint64 timestamp_ns, uint32 sequence, uint32
//   count,
//             count x int16 x, count x int16 y, count x int16 z, count x uint8
//             intensity
//
// A point coordinate is stored as an integer multiple of point_unit_um (2 mm by
// default: int16 covers
// +-65.5 m, the Mid360 range is 70 m) and decodes to q * unit. A quantized zero
// decodes to exactly 0.0f, so a miss (0,0,0) stays a miss. The intensity of the
// recordings is an integer 0..255, so it is stored exactly; other values are
// rounded and clamped, and counted in QuantStats. A point with a coordinate
// beyond the int16 range is written as a miss (all zero, intensity 0) and
// counted: clamping it to the range edge would put it at a wrong place, and a
// miss is dropped by the range filter like the sensor's own misses.

#include "FlatRecording.hh"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace mslam::chunk {

inline constexpr std::array<char, 8> kMagic{'M', 'S', 'C', 'H',
                                            'U', 'N', 'K', '1'};
inline constexpr std::uint32_t kVersion = 1;
inline constexpr std::uint32_t kDefaultPointUnitUm = 2000;

/// What the quantization did to the points of the scans written so far.
struct QuantStats {
  std::uint64_t points = 0;
  std::uint64_t clamped = 0; ///< points with a coordinate outside the int16
                             ///< range, written as misses
  std::uint64_t intensity_changed = 0; ///< intensities not an integer in 0..255
  double max_error_m = 0.0; ///< largest |original - decoded| over coordinates
};

namespace detail {

template <typename T> void put(std::vector<std::uint8_t> &out, T value) {
  const auto old_size = out.size();
  out.resize(old_size + sizeof(T));
  std::memcpy(out.data() + old_size, &value, sizeof(T));
}

/// The unit a decoder multiplies a quantized coordinate by. Same expression in
/// writer and reader.
inline float unitMetres(std::uint32_t point_unit_um) {
  return static_cast<float>(point_unit_um) * 1e-6F;
}

} // namespace detail

inline void
appendChunkHeader(std::vector<std::uint8_t> &out,
                  std::uint32_t point_unit_um = kDefaultPointUnitUm) {
  out.insert(out.end(), kMagic.begin(), kMagic.end());
  detail::put<std::uint32_t>(out, kVersion);
  detail::put<std::uint32_t>(out, point_unit_um);
}

/// IMU samples are not quantized: they are already float and small.
inline void appendImu(std::vector<std::uint8_t> &out,
                      const msensor::IMUData &imu) {
  flat::appendImu(out, imu);
}

/// Appends a scan with quantized points. Updates `stats`.
inline void appendQuantizedScan(std::vector<std::uint8_t> &out,
                                const msensor::Scan3DI &scan,
                                std::uint32_t point_unit_um,
                                QuantStats &stats) {
  const std::size_t count = scan.points.size();
  if (count > UINT32_MAX) {
    throw std::runtime_error("chunk: scan has too many points");
  }
  detail::put<std::uint8_t>(out, static_cast<std::uint8_t>(flat::Kind::Scan));
  detail::put<std::uint64_t>(out, scan.header.timestamp);
  detail::put<std::uint32_t>(out, scan.header.sequence_number);
  detail::put<std::uint32_t>(out, static_cast<std::uint32_t>(count));

  const auto base = out.size();
  out.resize(base + count * 7);
  const double unit = detail::unitMetres(point_unit_um);
  std::uint8_t *coords = out.data() + base;
  std::uint8_t *intensities = coords + 6 * count;
  for (std::size_t i = 0; i < count; ++i) {
    const msensor::Point3I &p = scan.points[i];
    const float values[3] = {p.x, p.y, p.z};
    std::int16_t stored[3] = {0, 0, 0};
    bool in_range = true;
    for (std::size_t c = 0; c < 3; ++c) {
      const long long q = std::llround(static_cast<double>(values[c]) / unit);
      if (q > 32767 || q < -32767) {
        in_range = false;
        break;
      }
      stored[c] = static_cast<std::int16_t>(q);
    }
    if (!in_range) {
      // Written as a miss: all three coordinates and the intensity zero.
      ++stats.clamped;
      for (std::size_t c = 0; c < 3; ++c) {
        stored[c] = 0;
      }
      intensities[i] = 0;
    } else {
      long long level = std::llround(static_cast<double>(p.intensity));
      if (level < 0 || level > 255 ||
          static_cast<float>(level) != p.intensity) {
        ++stats.intensity_changed;
        level = level < 0 ? 0 : (level > 255 ? 255 : level);
      }
      intensities[i] = static_cast<std::uint8_t>(level);
      for (std::size_t c = 0; c < 3; ++c) {
        const double decoded = static_cast<double>(stored[c]) * unit;
        const double error =
            std::fabs(decoded - static_cast<double>(values[c]));
        if (error > stats.max_error_m) {
          stats.max_error_m = error;
        }
      }
    }
    for (std::size_t c = 0; c < 3; ++c) {
      std::memcpy(coords + (c * count + i) * 2, &stored[c],
                  sizeof(std::int16_t));
    }
    ++stats.points;
  }
}

/// Decodes one chunk held in memory. Reads records in order; throws
/// std::runtime_error on a bad header or a truncated record.
class ChunkReader {
public:
  explicit ChunkReader(std::vector<std::uint8_t> bytes)
      : bytes_(std::move(bytes)) {
    if (bytes_.size() < kMagic.size() + 8 ||
        std::memcmp(bytes_.data(), kMagic.data(), kMagic.size()) != 0) {
      throw std::runtime_error("not an mslam chunk (bad magic)");
    }
    pos_ = kMagic.size();
    if (get<std::uint32_t>() != kVersion) {
      throw std::runtime_error("unsupported chunk version");
    }
    point_unit_um_ = get<std::uint32_t>();
    if (point_unit_um_ == 0) {
      throw std::runtime_error("chunk: point unit is zero");
    }
    unit_ = detail::unitMetres(point_unit_um_);
  }

  /// Decodes the next record into `out`. Returns false at the end of the chunk.
  bool next(flat::Record &out) {
    if (pos_ == bytes_.size()) {
      return false;
    }
    const auto kind = get<std::uint8_t>();
    switch (static_cast<flat::Kind>(kind)) {
    case flat::Kind::Imu:
      out.kind = flat::Kind::Imu;
      out.imu.header.timestamp = get<std::uint64_t>();
      out.imu.header.sequence_number = get<std::uint32_t>();
      out.imu.ax = get<float>();
      out.imu.ay = get<float>();
      out.imu.az = get<float>();
      out.imu.gx = get<float>();
      out.imu.gy = get<float>();
      out.imu.gz = get<float>();
      return true;
    case flat::Kind::Scan: {
      out.kind = flat::Kind::Scan;
      out.scan.header.timestamp = get<std::uint64_t>();
      out.scan.header.sequence_number = get<std::uint32_t>();
      const auto count = get<std::uint32_t>();
      const std::size_t bytes_needed = static_cast<std::size_t>(count) * 7;
      if (bytes_needed > bytes_.size() - pos_) {
        throw std::runtime_error("chunk: truncated scan");
      }
      out.scan.points.resize(count);
      const std::uint8_t *coords = bytes_.data() + pos_;
      const std::uint8_t *intensities =
          coords + 6 * static_cast<std::size_t>(count);
      for (std::size_t i = 0; i < count; ++i) {
        float xyz[3];
        for (std::size_t c = 0; c < 3; ++c) {
          std::int16_t q = 0;
          std::memcpy(&q, coords + (c * count + i) * 2, sizeof q);
          xyz[c] = static_cast<float>(q) * unit_;
        }
        out.scan.points[i] = {xyz[0], xyz[1], xyz[2],
                              static_cast<float>(intensities[i])};
      }
      pos_ += bytes_needed;
      return true;
    }
    }
    throw std::runtime_error("chunk: unknown record kind " +
                             std::to_string(kind));
  }

  std::uint32_t pointUnitUm() const noexcept { return point_unit_um_; }

private:
  template <typename T> T get() {
    if (sizeof(T) > bytes_.size() - pos_) {
      throw std::runtime_error("chunk: truncated record");
    }
    T value{};
    std::memcpy(&value, bytes_.data() + pos_, sizeof(T));
    pos_ += sizeof(T);
    return value;
  }

  std::vector<std::uint8_t> bytes_;
  std::size_t pos_ = 0;
  std::uint32_t point_unit_um_ = 0;
  float unit_ = 0.0F;
};

} // namespace mslam::chunk
