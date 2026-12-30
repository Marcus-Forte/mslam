#include "mslam/config/CameraConfig.hh"

#include "mslam/config/JsonSection.hh"

#include <limits>
#include <span>
#include <stdexcept>
#include <string>

namespace mslam {

namespace {

constexpr std::string_view k_what = "camera calibration";
constexpr double kMaxImageSide = 65500.0;   // of a JPEG
constexpr double kMaxTranslation = 10.0;    // m; catches millimetres
constexpr double kMaxTimeOffsetMs = 1000.0; // catches microseconds
constexpr double kAnyNumber = std::numeric_limits<double>::max();

[[noreturn]] void failKey(const char *key, const std::string &rule) {
  throw std::runtime_error(std::string(k_what) + ": '" + key + "' " + rule);
}

double readNumber(JsonSection &root, const char *key, double max_magnitude) {
  double value = 0.0;
  Json::Value list(Json::arrayValue);
  list.append(root.at(key));
  if (!readFiniteNumbers(list, std::span(&value, 1), max_magnitude)) {
    failKey(key, max_magnitude == kAnyNumber
                     ? "must be a number"
                     : "must be a number of at most " +
                           std::to_string(static_cast<int>(max_magnitude)));
  }
  return value;
}

double readFocalLength(JsonSection &root, const char *key) {
  const double value = readNumber(root, key, kAnyNumber);
  if (value <= 0.0) {
    failKey(key, "must be > 0");
  }
  return value;
}

unsigned int readImageSide(JsonSection &root, const char *key) {
  const Json::Value &node = root.at(key);
  if (!isIntegerToken(node) || node.asDouble() < 1.0 ||
      node.asDouble() > kMaxImageSide) {
    failKey(key, "must be a number of pixels");
  }
  return node.asUInt();
}

std::array<double, 3> readTriple(JsonSection &root, const char *key,
                                 double max_magnitude, const char *rule) {
  std::array<double, 3> value{};
  if (!readFiniteNumbers(root.at(key), value, max_magnitude)) {
    failKey(key, rule);
  }
  return value;
}

} // namespace

CameraCalibration loadCameraCalibration(const std::filesystem::path &path) {
  Json::Value json = parseObjectFile(path, k_what);
  JsonSection root(json);
  root.rejectUnknownKeys({"width", "height", "fx", "fy", "cx", "cy",
                          "translation", "rotation", "time_offset_ms"},
                         k_what);
  CameraCalibration camera;
  camera.width = readImageSide(root, "width");
  camera.height = readImageSide(root, "height");
  camera.fx = readFocalLength(root, "fx");
  camera.fy = readFocalLength(root, "fy");
  camera.cx = readNumber(root, "cx", kAnyNumber);
  camera.cy = readNumber(root, "cy", kAnyNumber);
  camera.translation =
      readTriple(root, "translation", kMaxTranslation,
                 "must be [x, y, z] in metres, each at most 10");
  camera.rotation = readTriple(root, "rotation", kAnyNumber,
                               "must be [roll, pitch, yaw] in radians");
  camera.time_offset_ms = readNumber(root, "time_offset_ms", kMaxTimeOffsetMs);
  return camera;
}

} // namespace mslam
