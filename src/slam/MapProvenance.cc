#include "mslam/slam/MapProvenance.hh"

#include "mslam/slam/NormalEstimator.hh"
#include "mslam/utils/FileHash.hh"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <map>
#include <spdlog/fmt/fmt.h>
#include <string>
#include <system_error>
#include <utility>

namespace mslam {

namespace {

constexpr std::string_view kPrefix = "mslam ";

// Shortest text that reads back as the same number.
template <typename T> std::string number(T value) {
  char buffer[64];
  const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
  return std::string(buffer, result.ptr);
}

std::string flag(bool value) { return value ? "true" : "false"; }

// A setting that shapes the map's points or its normals. `compared`: a
// localization with another value is warned; `numeric`: compared as a number;
// `shapes_normals`: the file's normals need the same value.
struct Setting {
  std::string key;
  std::string value;
  bool numeric;
  bool compared;
  bool shapes_normals = false;
};

std::vector<Setting> settingsOf(const SlamConfiguration &config) {
  const auto &map = config.map_parameters;
  const auto &pre = config.preprocessor;
  return {
      {"map.resolution", number(map.resolution), true, true, true},
      {"map.max_points_per_voxel", number(map.max_points_per_voxel), true, true,
       true},
      {"map.search_radius", number(map.search_radius), true, false, true},
      {"normals.version", number(NormalEstimator::kVersion), true, false, true},
      {"preprocessor.voxel_size", number(pre.voxel_size), true, true},
      {"preprocessor.downsample_filter",
       std::string(toString(pre.downsample_filter)), false, true},
      {"preprocessor.min_distance_to_center",
       number(pre.min_distance_to_center), true, true},
      {"preprocessor.min_intensity", number(pre.min_intensity), true, true},
      {"preprocessor.points_per_second", number(pre.points_per_second), true,
       false},
      {"preprocessor.deskew", flag(pre.deskew), false, true},
      {"preprocessor.deskew_translation", flag(pre.deskew_translation), false,
       true},
  };
}

bool sameValue(const Setting &setting, const std::string &other) {
  if (setting.value == other) {
    return true;
  }
  if (!setting.numeric) {
    return false;
  }
  double a = 0.0;
  double b = 0.0;
  const auto parse = [](const std::string &text, double &out) {
    const auto result =
        std::from_chars(text.data(), text.data() + text.size(), out);
    return result.ec == std::errc{} && result.ptr == text.data() + text.size();
  };
  if (!parse(setting.value, a) || !parse(other, b)) {
    return false;
  }
  return std::abs(a - b) <= 1e-6 * std::max(std::abs(a), std::abs(b));
}

// The mslam lines, last one wins for a repeated key.
std::map<std::string, std::string>
mslamEntries(std::span<const std::string> comments) {
  std::map<std::string, std::string> found;
  for (const auto &comment : comments) {
    if (!comment.starts_with(kPrefix)) {
      continue;
    }
    const std::string_view rest =
        std::string_view(comment).substr(kPrefix.size());
    const auto separator = rest.find(" = ");
    if (separator == std::string_view::npos) {
      continue;
    }
    found[std::string(rest.substr(0, separator))] =
        std::string(rest.substr(separator + 3));
  }
  return found;
}

} // namespace

std::string provenanceFloat(float value) { return number(value); }

std::string provenanceInteger(std::uint64_t value) { return number(value); }

std::string provenanceLine(std::string_view key, std::string_view value) {
  std::string line(kPrefix);
  line += key;
  line += " = ";
  line += value;
  return line;
}

std::vector<std::string> mapProvenanceComments(const SlamConfiguration &config,
                                               std::string_view recording,
                                               std::string_view config_path) {
  const bool in_map_frame = config.strategy == SlamStrategy::PoseGraph ||
                            config.mode == SlamMode::Localization;
  std::vector<std::string> lines;
  lines.push_back(
      provenanceLine("format_version", number(kMapProvenanceVersion)));
  lines.push_back(provenanceLine("strategy", toString(config.strategy)));
  lines.push_back(provenanceLine("frame", in_map_frame ? "map" : "odom"));
  for (const auto &setting : settingsOf(config)) {
    lines.push_back(provenanceLine(setting.key, setting.value));
  }
  lines.push_back(
      provenanceLine("recording", recording.empty() ? "unknown" : recording));
  lines.push_back(
      provenanceLine("config", config_path.empty() ? "unknown" : config_path));
  return lines;
}

std::vector<std::string>
mapProvenanceWarnings(std::span<const std::string> comments,
                      const SlamConfiguration &config) {
  const auto found = mslamEntries(comments);

  std::vector<std::string> warnings;
  if (found.empty()) {
    return warnings;
  }
  if (const auto version = found.find("format_version");
      version != found.end() &&
      version->second != number(kMapProvenanceVersion)) {
    warnings.push_back("the map's provenance has format version " +
                       version->second + ", this build reads " +
                       number(kMapProvenanceVersion) +
                       ": its settings were not checked against the "
                       "configuration");
    return warnings;
  }

  for (const auto &setting : settingsOf(config)) {
    if (!setting.compared) {
      continue;
    }
    const auto entry = found.find(setting.key);
    if (entry == found.end() || sameValue(setting, entry->second)) {
      continue;
    }
    warnings.push_back(setting.key + ": the map was made with " +
                       entry->second + ", the configuration has " +
                       setting.value);
  }
  return warnings;
}

std::string
mapNormalsHash(std::span<const std::shared_ptr<const PointCloud>> chunks,
               std::span<const Eigen::Vector3f> normals) {
  static_assert(sizeof(Point) == 4 * sizeof(float)); // no padding to hash
  std::uint64_t hash = kFnvOffset;
  for (const auto &chunk : chunks) {
    if (chunk) {
      hash = fnv1a64(std::as_bytes(std::span(*chunk)), hash);
    }
  }
  return fmt::format("fnv1a64:{:016x}", fnv1a64(std::as_bytes(normals), hash));
}

bool mapNormalsFit(std::span<const std::string> comments,
                   const SlamConfiguration &config,
                   std::span<const std::shared_ptr<const PointCloud>> chunks,
                   std::span<const Eigen::Vector3f> normals) {
  const auto found = mslamEntries(comments);
  const auto version = found.find("format_version");
  if (version == found.end() ||
      version->second != number(kMapProvenanceVersion)) {
    return false;
  }
  const bool same_settings =
      std::ranges::all_of(settingsOf(config), [&found](const Setting &s) {
        if (!s.shapes_normals) {
          return true;
        }
        const auto entry = found.find(s.key);
        return entry != found.end() && sameValue(s, entry->second);
      });
  const auto hash = found.find("normals.hash");
  return same_settings && hash != found.end() &&
         hash->second == mapNormalsHash(chunks, normals);
}

} // namespace mslam
