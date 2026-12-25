#include "mslam/slam/TumTrajectory.hh"
#include "mslam/slam/Deskew.hh"

#include "mslam/slam/SlamPipeline.hh"
#include "mslam/utils/CommandLine.hh"

#include <spdlog/fmt/fmt.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace mslam {

namespace {

constexpr std::int64_t kNsPerSecond = 1'000'000'000;
// Reader: how far from 1 the norm of a quaternion may be.
constexpr double kQuaternionNormTolerance = 1e-3;
constexpr std::size_t kColumns = 8;

[[noreturn]] void fail(const std::string &source, std::size_t line,
                       const std::string &what) {
  throw std::runtime_error(fmt::format("{}:{}: {}", source, line, what));
}

// "<seconds>[.<fraction>]" to integer nanoseconds without a double. Digits past
// the ninth fractional one round half up on the tenth.
std::optional<std::int64_t> parseStampNs(std::string_view text) {
  if (text.empty()) {
    return std::nullopt;
  }
  const std::size_t dot = text.find('.');
  const std::string_view seconds_text = text.substr(0, dot);
  const std::string_view fraction_text =
      dot == std::string_view::npos ? std::string_view{} : text.substr(dot + 1);
  const auto all_digits = [](std::string_view s) {
    return std::all_of(s.begin(), s.end(),
                       [](char c) { return c >= '0' && c <= '9'; });
  };
  if (seconds_text.empty() || !all_digits(seconds_text) ||
      !all_digits(fraction_text)) {
    return std::nullopt;
  }
  std::int64_t seconds = 0;
  const auto [end, error] = std::from_chars(
      seconds_text.data(), seconds_text.data() + seconds_text.size(), seconds);
  if (error != std::errc{} ||
      end != seconds_text.data() + seconds_text.size() ||
      seconds > (std::numeric_limits<std::int64_t>::max() - kNsPerSecond) /
                    kNsPerSecond) {
    return std::nullopt;
  }
  std::int64_t fraction = 0;
  for (std::size_t i = 0; i < 9; ++i) {
    fraction =
        fraction * 10 + (i < fraction_text.size() ? fraction_text[i] - '0' : 0);
  }
  if (fraction_text.size() > 9 && fraction_text[9] >= '5') {
    ++fraction; // may reach 1e9: the sum below carries it into the seconds
  }
  return seconds * kNsPerSecond + fraction;
}

std::string formatStamp(std::int64_t stamp_ns) {
  return fmt::format("{}.{:09}", stamp_ns / kNsPerSecond,
                     stamp_ns % kNsPerSecond);
}

// The parts of the header, in file order. The text is part of the file format.

// Which frame the poses are in, and for a localization which map.
void appendFrameLines(const TumExportInfo &info,
                      std::vector<std::string> &lines) {
  if (info.mode != SlamMode::Localization) {
    lines.emplace_back(
        info.strategy == SlamStrategy::PoseGraph
            ? "# frame = map (loop-corrected: each scan carries the "
              "correction of its keyframe)"
            : "# frame = odom (odometry strategy: no loop correction)");
    return;
  }
  lines.push_back(
      info.mode_segments.size() > 1
          ? fmt::format("# frame = map (localized against {} at the start, "
                        "then switched; see modes)",
                        info.localization_map)
          : fmt::format("# frame = map (localized against {}, frozen)",
                        info.localization_map));
  if (!info.localization_map_hash.empty()) {
    lines.push_back(fmt::format("# localization map hash = fnv1a64:{} (of "
                                "the file's bytes; not cryptographic)",
                                info.localization_map_hash));
  }
}

// Only for a run that switched mode.
void appendModesLine(const TumExportInfo &info,
                     std::vector<std::string> &lines) {
  if (info.mode_segments.size() <= 1) {
    return;
  }
  std::string modes;
  for (const ModeSegment &segment : info.mode_segments) {
    modes += fmt::format("{}{} from {}", modes.empty() ? "" : ", ",
                         toString(segment.mode),
                         segment.start_ns ? formatStamp(*segment.start_ns)
                                          : std::string("(no scan)"));
  }
  lines.push_back("# modes = " + modes +
                  " (the first scan of each segment; the rows are map-frame "
                  "poses in all of them)");
}

// What a pose is of, and how the run was set up.
void appendSensorLines(const TumExportInfo &info,
                       std::vector<std::string> &lines) {
  lines.emplace_back("# pose = LiDAR sensor frame in that frame (position in "
                     "m, unit quaternion)");
  lines.push_back(
      fmt::format("# points_per_second = {}", info.points_per_second));
  lines.push_back(fmt::format("# strategy = {}", toString(info.strategy)));
  if (!info.config_path.empty()) {
    lines.push_back(fmt::format("# config = {}", info.config_path));
  }
}

// The line readTumTrajectory()'s users take the deskew mode from.
void appendDeskewLine(const TumExportInfo &info, DeskewMode mode,
                      std::vector<std::string> &lines) {
  std::string_view meaning;
  switch (mode) {
  case DeskewMode::Translation:
    meaning = "rotation and translation (IMU-predicted velocity at the scan "
              "end), gyro bias subtracted: the pose is the sensor's at the "
              "timestamp";
    break;
  case DeskewMode::RotationOnly:
    meaning = "only the rotation is compensated, so the translation of each "
              "pose lags its rotation by about half a scan";
    break;
  case DeskewMode::Off:
    meaning = info.deskew ? "deskew is on but the IMU is off, so no scan is "
                            "deskewed: each pose is an average over the scan"
                          : "each pose is an average over the scan";
    break;
  }
  lines.push_back(fmt::format("# deskew = {}: {}", toString(mode), meaning));
}

void appendImuExtrinsicLine(const TumExportInfo &info,
                            std::vector<std::string> &lines) {
  if (!info.imu_extrinsic || !info.with_imu) {
    return;
  }
  const auto &t = info.imu_extrinsic->translation;
  const auto &r = info.imu_extrinsic->rotation;
  lines.push_back(fmt::format(
      "# imu extrinsic = translation {} {} {} m, rotation {} {} {} rad (the "
      "IMU in the LiDAR frame, R = Rx*Ry*Rz; IMU samples converted to the "
      "LiDAR frame)",
      t[0], t[1], t[2], r[0], r[1], r[2]));
}

// What the run did: seeds, keyframes, deskew counters.
void appendCountLines(const TumExportInfo &info, DeskewMode mode,
                      std::vector<std::string> &lines) {
  lines.push_back(fmt::format("# seed rows = {} (identity, not registered, not "
                              "deskewed)",
                              info.seed_rows));
  if (info.strategy == SlamStrategy::PoseGraph) {
    lines.push_back(fmt::format("# keyframes = {}, loop edges = {}",
                                info.keyframes, info.loop_edges));
  }
  lines.push_back(fmt::format("# scans whose deskew found no IMU sample = {}",
                              info.scans_deskew_without_imu));
  if (mode == DeskewMode::Translation) {
    lines.push_back(fmt::format(
        "# deskew scans: translated = {}, rotation-only (velocity not valid) "
        "= {}, velocity clamps = {}; points selected = {}, deskewed = {}",
        info.scans_translated, info.scans_rotation_only, info.velocity_clamps,
        info.points_selected, info.points_deskewed));
  }
}

// The fields of one row: the stamp, then x y z qx qy qz qw.
struct TumFields {
  std::int64_t stamp_ns = 0;
  std::array<double, kColumns - 1> values{};
};

TumFields parseFields(const std::vector<std::string> &tokens,
                      const std::string &source, std::size_t line_number) {
  if (tokens.size() != kColumns) {
    fail(source, line_number,
         fmt::format("expected {} fields (t x y z qx qy qz qw), got {}",
                     kColumns, tokens.size()));
  }
  const auto stamp = parseStampNs(tokens[0]);
  if (!stamp) {
    fail(source, line_number,
         fmt::format("malformed timestamp '{}' (expected "
                     "<seconds>[.<fraction>])",
                     tokens[0]));
  }
  TumFields fields;
  fields.stamp_ns = *stamp;
  for (std::size_t i = 1; i < kColumns; ++i) {
    const auto value = cli::parseNumber<double>(tokens[i]);
    if (!value) {
      fail(source, line_number,
           fmt::format("field {} is not a number: '{}'", i + 1, tokens[i]));
    }
    if (!std::isfinite(*value)) {
      fail(source, line_number,
           fmt::format("field {} is not finite: '{}'", i + 1, tokens[i]));
    }
    fields.values[i - 1] = *value;
  }
  return fields;
}

Eigen::Affine3d parsePose(const TumFields &fields, const std::string &source,
                          std::size_t line_number) {
  const auto &v = fields.values;
  Eigen::Quaterniond q(v[6], v[3], v[4], v[5]); // (w, x, y, z)
  const double norm = q.norm();
  if (std::abs(norm - 1.0) > kQuaternionNormTolerance) {
    fail(source, line_number,
         fmt::format("quaternion norm {:.6f} is not close to 1", norm));
  }
  q.normalize();
  return Eigen::Affine3d(Eigen::Translation3d(v[0], v[1], v[2]) * q);
}

} // namespace

std::optional<std::string> tumExportRefusal(const SlamConfiguration &config) {
  if (!config.with_lidar) {
    return "the LiDAR is off (lidar: false): no scan is registered, so there "
           "is no trajectory to export";
  }
  if (config.preprocessor.points_per_second == 0) {
    return "preprocessor.points_per_second is 0: the scans have no per-point "
           "timing, so the stamp would be the first point's time, not the "
           "scan's last point";
  }
  return std::nullopt;
}

SlamConfiguration startConfiguration(SlamConfiguration config,
                                     const SlamPipeline &pipeline) {
  if (config.mode != SlamMode::Localization) {
    return config;
  }
  if (pipeline.modeSegments().front().mode == SlamMode::Mapping) {
    config.mode = SlamMode::Mapping; // Reset: the map is gone
    config.localization.map.clear();
  } else if (!pipeline.localizationMapPath().empty()) {
    // The file that was read, where the setting names a run folder.
    config.localization.map = pipeline.localizationMapPath();
  }
  return config;
}

TumExportInfo describeTumExport(const SlamConfiguration &as_configured,
                                std::string config_path,
                                const SlamPipeline &pipeline) {
  return describeTumExport(as_configured, std::move(config_path), pipeline,
                           pipeline.runGraph());
}

TumExportInfo describeTumExport(const SlamConfiguration &as_configured,
                                std::string config_path,
                                const SlamPipeline &pipeline,
                                const RunGraph &graph) {
  const SlamConfiguration config = startConfiguration(as_configured, pipeline);
  TumExportInfo info;
  info.strategy = config.strategy;
  info.mode = config.mode;
  info.localization_map = config.localization.map;
  info.localization_map_hash = pipeline.localizationMapHash();
  info.mode_segments = pipeline.modeSegments();
  info.points_per_second = config.preprocessor.points_per_second;
  info.config_path = std::move(config_path);
  info.deskew = config.preprocessor.deskew;
  info.deskew_translation = config.preprocessor.deskew_translation;
  info.with_imu = config.with_imu;
  info.imu_extrinsic = config.imu_extrinsic;
  for (const ScanRecord &record : pipeline.scanRecords()) {
    info.seed_rows += record.seed ? 1 : 0;
  }
  // Of the whole run: a switch to localization ends the back end.
  info.keyframes = graph.keyframes.size();
  info.loop_edges = static_cast<std::size_t>(
      std::ranges::count(graph.edges, EdgeKind::Loop, &PoseEdge::kind));
  const Preprocessor::Stats &stats = pipeline.preprocessStats();
  info.scans_deskew_without_imu = stats.scans_deskew_without_imu;
  info.scans_translated = stats.scans_translated;
  info.scans_rotation_only = stats.scans_rotation_only;
  info.velocity_clamps = stats.velocity_clamps;
  info.points_selected = stats.points_selected;
  info.points_deskewed = stats.points_deskewed;
  return info;
}

std::vector<std::string> tumHeaderLines(const TumExportInfo &info) {
  const DeskewMode mode =
      deskewModeFor(info.deskew && info.with_imu, info.deskew_translation);
  std::vector<std::string> lines;
  lines.emplace_back("# TUM trajectory written by mslam");
  lines.emplace_back("# columns: timestamp x y z qx qy qz qw");
  lines.emplace_back(
      "# timestamp = time of the scan's last point (registration "
      "time), seconds");
  appendFrameLines(info, lines);
  appendModesLine(info, lines);
  appendSensorLines(info, lines);
  appendDeskewLine(info, mode, lines);
  appendImuExtrinsicLine(info, lines);
  appendCountLines(info, mode, lines);
  return lines;
}

std::string formatTumPose(const Eigen::Affine3d &pose, char separator) {
  // From the rotation matrix; normalised, in the canonical hemisphere.
  const Eigen::Matrix3d rotation = pose.linear();
  Eigen::Quaterniond q(rotation);
  q.normalize();
  if (q.w() < 0.0) {
    q.coeffs() = -q.coeffs();
  }
  const Eigen::Vector3d t = pose.translation();
  return fmt::format(
      "{1:.9f}{0}{2:.9f}{0}{3:.9f}{0}{4:.9f}{0}{5:.9f}{0}{6:.9f}{0}{7:.9f}",
      separator, t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w());
}

void writeTumTrajectory(std::ostream &out, const TumExportInfo &info,
                        std::span<const StampedPose> poses) {
  std::size_t non_increasing = 0;
  for (std::size_t i = 0; i < poses.size(); ++i) {
    if (poses[i].stamp_ns < 0) {
      throw std::invalid_argument(
          fmt::format("TUM trajectory: row {} has a negative stamp", i));
    }
    if (i > 0 && poses[i].stamp_ns <= poses[i - 1].stamp_ns) {
      ++non_increasing;
    }
  }

  std::string text;
  for (const std::string &line : tumHeaderLines(info)) {
    text += line;
    text += '\n';
  }
  if (non_increasing > 0) {
    text += fmt::format("# WARNING: {} stamps are not greater than the one "
                        "before; readTumTrajectory() refuses this file\n",
                        non_increasing);
  }
  for (const StampedPose &row : poses) {
    text += fmt::format("{} {}\n", formatStamp(row.stamp_ns),
                        formatTumPose(row.pose, ' '));
  }
  out.write(text.data(), static_cast<std::streamsize>(text.size()));
}

std::vector<StampedPose> readTumTrajectory(std::istream &in,
                                           const std::string &source) {
  std::vector<StampedPose> rows;
  std::string line;
  std::size_t line_number = 0;
  while (std::getline(in, line)) {
    ++line_number;
    std::istringstream fields(line);
    std::vector<std::string> tokens;
    for (std::string token; fields >> token;) {
      tokens.push_back(std::move(token));
    }
    if (tokens.empty() || tokens.front().front() == '#') {
      continue;
    }
    const TumFields values = parseFields(tokens, source, line_number);
    if (!rows.empty() && values.stamp_ns <= rows.back().stamp_ns) {
      fail(source, line_number,
           fmt::format("timestamp {} is not greater than the previous one "
                       "({})",
                       tokens[0], formatStamp(rows.back().stamp_ns)));
    }
    StampedPose row;
    row.stamp_ns = values.stamp_ns;
    row.pose = parsePose(values, source, line_number);
    rows.push_back(row);
  }
  return rows;
}

std::vector<StampedPose> loadTumTrajectory(const std::filesystem::path &path) {
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error(
        fmt::format("cannot open {} for reading", path.string()));
  }
  return readTumTrajectory(file, path.string());
}

} // namespace mslam
