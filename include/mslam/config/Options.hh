#pragma once

#include <optional>
#include <spdlog/common.h>
#include <stdexcept>
#include <string>
#include <string_view>

// The choices a configuration offers, and their spellings.
namespace mslam {

enum class DownsampleFilter { VoxelGrid, VoxelHash };
/// How the IMU enters the estimate when `with_imu` is on.
/// PreintegrationFactor: the IMU is a residual of the joint optimization
/// (pose, velocity, biases). DeadReckoning: the IMU is only integrated forward
/// and that pose seeds a pose-only scan registration.
enum class ImuFusion { PreintegrationFactor, DeadReckoning };
/// Which estimator runs. Odometry: LiDAR-inertial odometry only (default).
/// PoseGraph: the same odometry plus a keyframe pose-graph back end with loop
/// closure; see `PoseGraphParameters`.
enum class SlamStrategy { Odometry, PoseGraph };
/// The residual of the per-scan registration. PointToPlane: the distance of a
/// scan point to the plane through its map correspondence (default).
/// PointToPoint: the 3D distance to the correspondence itself.
enum class RegistrationMetric { PointToPlane, PointToPoint };
/// What the run does with the map. Mapping: the map is built from the scans
/// (with the strategy above). Localization: a given map is frozen and every
/// scan is only registered against it; the pose is in that map's frame. The
/// config's `slam.mode` is the START mode; it is not a third strategy so that
/// a later runtime switch can go either way and keep `SlamStrategy` as the
/// mapping strategy (docs/localization_history.md).
enum class SlamMode { Mapping, Localization };

/// \throws std::runtime_error for a level log_level cannot name.
inline constexpr std::string_view toString(spdlog::level::level_enum level) {
  switch (level) {
  case spdlog::level::trace:
    return "TRACE";
  case spdlog::level::debug:
    return "DEBUG";
  case spdlog::level::info:
    return "INFO";
  case spdlog::level::warn:
    return "WARNING";
  case spdlog::level::err:
    return "ERROR";
  default: // critical, off: no log_level spells them
    break;
  }

  throw std::runtime_error("Invalid log level");
}

/// Parses the `log_level` strings of the JSON configurations.
/// \throws std::runtime_error for any other string.
inline spdlog::level::level_enum parseLogLevel(const std::string &log_level) {
  if (log_level == "trace") {
    return spdlog::level::trace;
  }
  if (log_level == "debug") {
    return spdlog::level::debug;
  }
  if (log_level == "info") {
    return spdlog::level::info;
  }
  if (log_level == "warning") {
    return spdlog::level::warn;
  }
  if (log_level == "error") {
    return spdlog::level::err;
  }

  throw std::runtime_error("Invalid log_level field: " + log_level);
}

inline constexpr std::string_view toString(DownsampleFilter filter) {
  switch (filter) {
  case DownsampleFilter::VoxelGrid:
    return "voxel_grid";
  case DownsampleFilter::VoxelHash:
    return "voxel_hash";
  }

  throw std::runtime_error("Invalid downsample filter");
}

inline constexpr std::string_view toString(ImuFusion fusion) {
  switch (fusion) {
  case ImuFusion::PreintegrationFactor:
    return "preintegration_factor";
  case ImuFusion::DeadReckoning:
    return "dead_reckoning";
  }

  throw std::runtime_error("Invalid IMU fusion");
}

inline constexpr std::string_view toString(SlamStrategy strategy) {
  switch (strategy) {
  case SlamStrategy::Odometry:
    return "odometry";
  case SlamStrategy::PoseGraph:
    return "pose_graph";
  }

  throw std::runtime_error("Invalid SLAM strategy");
}

inline constexpr std::string_view toString(RegistrationMetric metric) {
  switch (metric) {
  case RegistrationMetric::PointToPlane:
    return "point_to_plane";
  case RegistrationMetric::PointToPoint:
    return "point_to_point";
  }

  throw std::runtime_error("Invalid registration metric");
}

inline constexpr std::string_view toString(SlamMode mode) {
  switch (mode) {
  case SlamMode::Mapping:
    return "mapping";
  case SlamMode::Localization:
    return "localization";
  }

  throw std::runtime_error("Invalid SLAM mode");
}

/// The inverse of toString(SlamStrategy): nullopt for any other text. Shared by
/// the JSON config and the command lines, so they accept the same spellings.
inline std::optional<SlamStrategy> parseSlamStrategy(std::string_view text) {
  if (text == toString(SlamStrategy::Odometry)) {
    return SlamStrategy::Odometry;
  }
  if (text == toString(SlamStrategy::PoseGraph)) {
    return SlamStrategy::PoseGraph;
  }
  return std::nullopt;
}

/// The inverse of toString(RegistrationMetric): nullopt for any other text.
inline std::optional<RegistrationMetric>
parseRegistrationMetric(std::string_view text) {
  if (text == toString(RegistrationMetric::PointToPlane)) {
    return RegistrationMetric::PointToPlane;
  }
  if (text == toString(RegistrationMetric::PointToPoint)) {
    return RegistrationMetric::PointToPoint;
  }
  return std::nullopt;
}

/// The inverse of toString(SlamMode): nullopt for any other text.
inline std::optional<SlamMode> parseSlamMode(std::string_view text) {
  if (text == toString(SlamMode::Mapping)) {
    return SlamMode::Mapping;
  }
  if (text == toString(SlamMode::Localization)) {
    return SlamMode::Localization;
  }
  return std::nullopt;
}

} // namespace mslam
