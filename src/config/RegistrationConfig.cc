#include "mslam/config/RegistrationConfig.hh"

#include "jsoncpp/json/reader.h"
#include "jsoncpp/json/writer.h"
#include "mslam/config/JsonSection.hh"
#include "mslam/config/Options.hh"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <ostream>
#include <stdexcept>
#include <string_view>

namespace mslam {

namespace {

[[noreturn]] void fail(const std::string &what) {
  throw std::runtime_error(what);
}

// Parses a JSON document with comments whose root must be an object. Duplicate
// keys are rejected: the last one would silently win otherwise.
Json::Value parseObjectFile(const std::filesystem::path &path,
                            std::string_view what) {
  std::ifstream file(path);
  if (!file) {
    fail("cannot open " + std::string(what) + " " + path.string());
  }
  Json::CharReaderBuilder builder;
  builder["allowComments"] = true;
  builder["rejectDupKeys"] = true;
  Json::Value root;
  std::string errors;
  if (!Json::parseFromStream(builder, file, &root, &errors)) {
    fail("cannot parse " + std::string(what) + " " + path.string() + ": " +
         errors);
  }
  if (!root.isObject()) {
    fail(std::string(what) + " " + path.string() +
         ": the top level must be an object");
  }
  return root;
}

constexpr std::string_view k_what = "registration config";

[[noreturn]] void failKey(const JsonSection &section, std::string_view key,
                          const std::string &rule) {
  fail("registration config: '" + section.path(key) + "' " + rule);
}

// The reads below leave `value` untouched for an absent key; an explicit null
// is a value of the wrong type.

// A finite number > 0 that is still finite and > 0 as a float.
void readPositiveFloat(JsonSection &section, const char *key, float &value) {
  if (!section.has(key)) {
    return;
  }
  const Json::Value &node = section.at(key);
  if (!node.isNumeric()) {
    failKey(section, key, "must be a number");
  }
  const double number = node.asDouble();
  const auto as_float = static_cast<float>(number);
  if (!std::isfinite(number) || !std::isfinite(as_float) || as_float <= 0.0F) {
    failKey(section, key, "must be finite and > 0");
  }
  value = as_float;
}

// An integer in [min, max] (2.0 counts as one).
template <typename T>
void readInteger(JsonSection &section, const char *key, T &value,
                 std::int64_t min, std::int64_t max) {
  if (!section.has(key)) {
    return;
  }
  const Json::Value &node = section.at(key);
  if (!node.isIntegral()) {
    failKey(section, key, "must be an integer");
  }
  const double number = node.asDouble();
  if (number < static_cast<double>(min) || number > static_cast<double>(max)) {
    failKey(section, key,
            "must be in [" + std::to_string(min) + ", " + std::to_string(max) +
                "]");
  }
  value = static_cast<T>(node.asInt64());
}

// The object @p key of @p root, if it is there.
std::optional<JsonSection> optionalSection(JsonSection &root, const char *key) {
  if (!root.has(key)) {
    return std::nullopt;
  }
  Json::Value &node = root.at(key);
  if (!node.isObject()) {
    failKey(root, key, "must be an object");
  }
  return JsonSection(node, key);
}

void parseMapSection(JsonSection map, RegistrationConfig &config) {
  map.rejectUnknownKeys({"resolution", "max_points_per_voxel"}, k_what);
  readPositiveFloat(map, "resolution", config.map_resolution);
  readInteger(map, "max_points_per_voxel", config.max_points_per_voxel, 1,
              1'000'000);
}

void parseRegistrationSection(JsonSection registration,
                              RegistrationConfig &config) {
  registration.rejectUnknownKeys({"reg_iterations", "optimizer_iterations",
                                  "max_correspondence_distance", "num_threads"},
                                 k_what);
  readInteger(registration, "reg_iterations", config.reg_iterations, 1,
              1'000'000);
  readInteger(registration, "optimizer_iterations", config.optimizer_iterations,
              1, 1'000'000);
  readPositiveFloat(registration, "max_correspondence_distance",
                    config.max_correspondence_distance);
  readInteger(registration, "num_threads", config.num_threads, 0, 256);
}

} // namespace

RegistrationConfig loadRegistrationConfig(const std::filesystem::path &path) {
  Json::Value json = parseObjectFile(path, k_what);
  JsonSection root(json);
  // SYCL was removed: name the replacement instead of "unknown key".
  if (root.has("sycl")) {
    fail("registration config: the \"sycl\" block was removed: SYCL is gone; "
         "use registration.num_threads for threads");
  }
  root.rejectUnknownKeys({"log_level", "voxel_size", "map", "registration"},
                         k_what);

  RegistrationConfig config;
  if (root.has("log_level")) {
    const Json::Value &level = root.at("log_level");
    if (!level.isString()) {
      failKey(root, "log_level", "must be a string");
    }
    config.log_level = parseLogLevel(level.asString());
  }
  readPositiveFloat(root, "voxel_size", config.voxel_size);
  if (const auto map = optionalSection(root, "map")) {
    parseMapSection(*map, config);
  }
  if (const auto registration = optionalSection(root, "registration")) {
    parseRegistrationSection(*registration, config);
  }
  return config;
}

PoseMap loadPoseFile(const std::filesystem::path &path) {
  const Json::Value root = parseObjectFile(path, "poses file");
  PoseMap poses;
  for (const auto &name : root.getMemberNames()) {
    const Json::Value &value = root[name];
    if (!value.isArray() || value.size() != 6) {
      fail("poses file " + path.string() + ": '" + name +
           "' must be an array of 6 numbers [x, y, z, roll, pitch, yaw]");
    }
    Pose3D pose;
    for (Json::ArrayIndex i = 0; i < 6; ++i) {
      if (!value[i].isNumeric() || !std::isfinite(value[i].asDouble())) {
        fail("poses file " + path.string() + ": '" + name + "' element " +
             std::to_string(i) + " must be a finite number");
      }
      pose(static_cast<Eigen::Index>(i)) = value[i].asDouble();
    }
    poses.emplace(name, pose);
  }
  return poses;
}

std::vector<std::optional<Pose3D>>
resolvePoses(const PoseMap &poses, std::span<const std::string> inputs) {
  std::vector<std::optional<Pose3D>> resolved(inputs.size());
  for (const auto &[key, pose] : poses) {
    std::optional<std::size_t> match;
    for (std::size_t i = 0; i < inputs.size(); ++i) {
      const bool matches =
          key == inputs[i] ||
          key == std::filesystem::path(inputs[i]).filename().string();
      if (!matches) {
        continue;
      }
      if (match.has_value()) {
        fail("poses file: key '" + key + "' matches both '" + inputs[*match] +
             "' and '" + inputs[i] + "'");
      }
      match = i;
    }
    if (!match.has_value()) {
      fail("poses file: key '" + key + "' matches none of the input files");
    }
    if (resolved[*match].has_value()) {
      fail("poses file: input '" + inputs[*match] +
           "' has more than one pose (a key as typed and one by file name)");
    }
    resolved[*match] = pose;
  }
  return resolved;
}

void savePoseFile(std::ostream &out,
                  std::span<const std::pair<std::string, Pose3D>> poses) {
  out << "// Pose of each cloud's own frame in the common frame:\n"
         "// [x, y, z, roll, pitch, yaw] (m, rad; R = Rx(roll) * Ry(pitch) * "
         "Rz(yaw)).\n"
         "// Written by register_scans; it can be passed back as --poses.\n"
         "{\n";
  for (std::size_t i = 0; i < poses.size(); ++i) {
    const auto &[name, pose] = poses[i];
    out << "    " << Json::valueToQuotedString(name.c_str()) << ": [";
    for (Eigen::Index k = 0; k < 6; ++k) {
      char number[40];
      std::snprintf(number, sizeof(number), "%.17g", pose(k));
      out << (k == 0 ? "" : ", ") << number;
    }
    out << "]" << (i + 1 < poses.size() ? "," : "") << "\n";
  }
  out << "}\n";
  out.flush();
  if (!out) {
    fail("failed to write the poses file");
  }
}

void savePoseFile(const std::filesystem::path &path,
                  std::span<const std::pair<std::string, Pose3D>> poses) {
  std::ofstream out(path, std::ios::trunc);
  if (!out) {
    fail("cannot open " + path.string() + " for writing");
  }
  savePoseFile(out, poses);
}

} // namespace mslam
