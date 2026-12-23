#pragma once

#include "mslam/common/Points.hh"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>

// The time of the points within a scan (docs/arch.md, "Time convention").
//
// `header.timestamp` is the time of the first point, in integer nanoseconds,
// and the points follow at a constant rate (`points_per_second`). The scan END
// is the time of the LAST point: the IMU is integrated up to it, the deskew
// expresses the points in the sensor frame of that time, and a scan is
// registered at it. With `points_per_second` 0 there is no per-point timing and
// a scan has its header stamp only.
namespace mslam {

/// The time of point @p index of a scan, in nanoseconds after the first point:
/// `llround(index * 1e9 / points_per_second)`. @p points_per_second must not be
/// 0.
inline std::int64_t pointOffsetNs(std::size_t index,
                                  unsigned int points_per_second) {
  return std::llround(static_cast<double>(index) * 1e9 /
                      static_cast<double>(points_per_second));
}

/// The scan end of @p scan in nanoseconds (an empty scan ends where it starts),
/// or nullopt without per-point timing.
inline std::optional<std::uint64_t>
scanEndTimestamp(const Scan &scan, unsigned int points_per_second) {
  if (points_per_second == 0) {
    return std::nullopt;
  }
  const std::int64_t span_ns =
      scan.points.empty()
          ? 0
          : pointOffsetNs(scan.points.size() - 1, points_per_second);
  return scan.header.timestamp + static_cast<std::uint64_t>(span_ns);
}

/// The time a scan is registered at: its scan end, or the header stamp without
/// per-point timing.
inline std::int64_t registrationTimeNs(const Scan &scan,
                                       unsigned int points_per_second) {
  return static_cast<std::int64_t>(scanEndTimestamp(scan, points_per_second)
                                       .value_or(scan.header.timestamp));
}

} // namespace mslam
