#include "mslam/slam/run/RunFolder.hh"

#include "mslam/config/JsonConfig.hh"
#include "mslam/config/JsonSection.hh"
#include "mslam/utils/FileHash.hh"

#include "jsoncpp/json/reader.h"

#include <cstdint>
#include <fstream>
#include <spdlog/fmt/fmt.h>
#include <stdexcept>
#include <system_error>
#include <utility>

namespace mslam {

namespace {

// The member `key` of `section`, of the type `is` tests for.
const Json::Value &field(JsonSection &section, const char *key,
                         bool (Json::Value::*is)() const) {
  const Json::Value &value = section.at(key);
  if (!(value.*is)()) {
    throw std::runtime_error("missing or wrong field " + section.path(key));
  }
  return value;
}

std::string text(JsonSection &section, const char *key) {
  return field(section, key, &Json::Value::isString).asString();
}

std::size_t count(JsonSection &section, const char *key) {
  return static_cast<std::size_t>(
      field(section, key, &Json::Value::isUInt64).asUInt64());
}

// The member `key`, an object.
JsonSection object(JsonSection &section, const char *key) {
  field(section, key, &Json::Value::isObject);
  return JsonSection(section.at(key), section.path(key));
}

std::vector<ConfigOverride> parseOverrides(JsonSection &root) {
  field(root, "overrides", &Json::Value::isArray);
  std::vector<ConfigOverride> overrides;
  for (Json::Value &item : root.at("overrides")) {
    JsonSection entry(item, "overrides");
    if (entry.at("value").isNull()) {
      throw std::runtime_error("missing or wrong field overrides.value");
    }
    overrides.push_back(
        {text(entry, "key"), entry.at("value"), text(entry, "from")});
  }
  return overrides;
}

std::vector<ModeSegment> parseModes(JsonSection &root) {
  field(root, "modes", &Json::Value::isArray);
  std::vector<ModeSegment> modes;
  for (Json::Value &item : root.at("modes")) {
    JsonSection entry(item, "modes");
    const auto mode = parseSlamMode(text(entry, "mode"));
    if (!mode) {
      throw std::runtime_error("missing or wrong field modes.mode");
    }
    ModeSegment segment{*mode, std::nullopt};
    if (entry.has("first_scan_ns")) {
      segment.start_ns =
          field(entry, "first_scan_ns", &Json::Value::isInt64).asInt64();
    }
    modes.push_back(segment);
  }
  return modes;
}

RunSource parseSource(JsonSection &root) {
  if (root.has("sensor")) {
    return {.live = true, .name = text(root, "sensor"), .hash = {}};
  }
  JsonSection recording = object(root, "recording");
  return {.live = false,
          .name = text(recording, "path"),
          .hash = text(recording, "hash")};
}

RunCounts parseCounts(JsonSection &root) {
  JsonSection counts = object(root, "counts");
  return {.poses = count(counts, "poses"),
          .map_points = count(counts, "map_points"),
          .keyframes = count(counts, "keyframes"),
          .odometry_edges = count(counts, "odometry_edges"),
          .loop_closures = count(counts, "loop_closures"),
          .images = count(counts, "images")};
}

// "fnv1a64:<hex>" of run.json to the digits.
std::string parseHash(const std::string &hash) {
  constexpr std::string_view kPrefix = "fnv1a64:";
  if (!hash.starts_with(kPrefix)) {
    throw std::runtime_error("a hash that is not fnv1a64: " + hash);
  }
  return hash.substr(kPrefix.size());
}

RunInfo parseRunInfo(Json::Value &json) {
  JsonSection root(json);
  // First: another version may have other fields.
  const auto version =
      field(root, "format_version", &Json::Value::isInt).asInt();
  if (version < 1 || version > kRunFormatVersion) {
    throw std::runtime_error(
        fmt::format("format version {}, this build reads 1 to {}", version,
                    kRunFormatVersion));
  }

  RunInfo info;
  info.commit = text(root, "mslam_commit");
  info.config_path = text(root, "config");
  info.overrides = parseOverrides(root);
  info.source = parseSource(root);
  if (!info.source.live) {
    info.source.hash = parseHash(info.source.hash);
  }
  const auto strategy = parseSlamStrategy(text(root, "strategy"));
  if (!strategy) {
    throw std::runtime_error("missing or wrong field strategy");
  }
  info.strategy = *strategy;
  const std::string frame = text(root, "frame");
  if (frame != "map" && frame != "odom") {
    throw std::runtime_error("missing or wrong field frame");
  }
  info.map_frame = frame == "map";
  info.modes = parseModes(root);
  if (root.has("loaded_map")) {
    JsonSection map = object(root, "loaded_map");
    info.loaded_map = {text(map, "path"), parseHash(text(map, "hash"))};
  }
  info.counts = parseCounts(root);
  return info;
}

// True when both paths name the same file, or would once created.
bool sameFile(const std::filesystem::path &a, const std::filesystem::path &b) {
  std::error_code error;
  if (std::filesystem::equivalent(a, b, error)) {
    return true; // hard links too
  }
  std::error_code error_a;
  std::error_code error_b;
  const auto canonical_a = std::filesystem::weakly_canonical(a, error_a);
  const auto canonical_b = std::filesystem::weakly_canonical(b, error_b);
  if (error_a || error_b) {
    return a.lexically_normal() == b.lexically_normal();
  }
  return canonical_a == canonical_b;
}

} // namespace

RunInfo openRun(const std::filesystem::path &folder) {
  const std::filesystem::path path = folder / "run.json";
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    throw std::runtime_error(
        folder.string() + " is not a complete run: it has no run.json (a save "
                          "that was cut short, or no run at all)");
  }
  try {
    Json::Value json;
    file >> json;
    return parseRunInfo(json);
  } catch (const std::exception &error) {
    throw std::runtime_error(path.string() + ": " + error.what());
  }
}

std::filesystem::path resolveMapFile(const std::filesystem::path &path) {
  if (!std::filesystem::is_directory(path)) {
    return path;
  }
  const RunInfo info = openRun(path);
  const std::filesystem::path map = path / "map.ply";
  if (!std::filesystem::is_regular_file(map)) {
    if (info.counts.map_points > 0) {
      throw std::runtime_error("the map.ply of the run " + path.string() +
                               " is missing");
    }
    throw std::runtime_error(
        "the run " + path.string() + " has no map of its own" +
        (info.loaded_map ? "; it localized in " + info.loaded_map->path
                         : std::string()));
  }
  return map;
}

void refuseToOverwriteRunFile(const std::filesystem::path &file) {
  // A path that cannot be followed is left to the open that will fail on it.
  std::error_code error;
  const std::filesystem::path target = std::filesystem::canonical(file, error);
  if (error) {
    return; // no such file: a new one
  }
  std::filesystem::path run = target.parent_path();
  if (!std::filesystem::exists(run / "run.json", error)) {
    if (run.filename() != "keyframes" && run.filename() != "images") {
      return;
    }
    run = run.parent_path();
    if (!std::filesystem::exists(run / "run.json", error)) {
      return;
    }
  }
  throw std::runtime_error(file.string() + " is a file of the saved run " +
                           run.string() +
                           " and is not overwritten; choose another name");
}

void refuseToOverwriteLoadedMap(const std::filesystem::path &file,
                                const SlamConfiguration &config) {
  if (config.mode != SlamMode::Localization) {
    return;
  }
  const std::filesystem::path map = resolveMapFile(config.localization.map);
  if (sameFile(file, map)) {
    throw std::runtime_error("--save-map " + file.string() +
                             " is the map being localized in (" + map.string() +
                             "); choose another file");
  }
}

SlamConfiguration loadRunConfiguration(const std::filesystem::path &folder,
                                       const RunInfo &info) {
  const std::filesystem::path path = folder / "config.jsonc";
  try {
    return parseConfig(readConfigText(path),
                       std::filesystem::path(info.config_path).parent_path(),
                       info.overrides);
  } catch (const std::exception &error) {
    throw std::runtime_error(path.string() + ": " + error.what());
  }
}

bool checkRecording(const RunInfo &info,
                    const std::filesystem::path &recording) {
  if (info.source.live) {
    return false;
  }
  const std::string hash = fnv1a64HexOfFile(recording);
  if (hash != info.source.hash) {
    throw std::runtime_error(fmt::format(
        "{} is not the recording of the run: its hash is fnv1a64:{}, run.json "
        "has fnv1a64:{} ({})",
        recording.string(), hash, info.source.hash, info.source.name));
  }
  return true;
}

} // namespace mslam
