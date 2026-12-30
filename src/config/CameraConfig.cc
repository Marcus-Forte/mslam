#include "mslam/config/CameraConfig.hh"

#include "mslam/config/JsonSection.hh"

#include <limits>
#include <ostream>
#include <span>
#include <stdexcept>
#include <string>

namespace mslam {

namespace {

constexpr double kMaxImageSide = 65500.0;   // of a JPEG
constexpr double kMaxTranslation = 10.0;    // m; catches millimetres
constexpr double kMaxTimeOffsetMs = 1000.0; // catches microseconds
constexpr double kAnyNumber = std::numeric_limits<double>::max();

[[noreturn]] void failKey(const JsonSection &block, const char *key,
                          const std::string &rule) {
  throw std::runtime_error("Invalid " + block.path(key) + " setting: it " +
                           rule);
}

double readNumber(JsonSection &block, const char *key, double max_magnitude) {
  double value = 0.0;
  Json::Value list(Json::arrayValue);
  list.append(block.at(key));
  if (!readFiniteNumbers(list, std::span(&value, 1), max_magnitude)) {
    failKey(block, key,
            max_magnitude == kAnyNumber
                ? "must be a number"
                : "must be a number of at most " +
                      std::to_string(static_cast<int>(max_magnitude)));
  }
  return value;
}

double readFocalLength(JsonSection &block, const char *key) {
  const double value = readNumber(block, key, kAnyNumber);
  if (value <= 0.0) {
    failKey(block, key, "must be > 0");
  }
  return value;
}

unsigned int readImageSide(JsonSection &block, const char *key) {
  const Json::Value &node = block.at(key);
  if (!isIntegerToken(node) || node.asDouble() < 1.0 ||
      node.asDouble() > kMaxImageSide) {
    failKey(block, key, "must be a number of pixels");
  }
  return node.asUInt();
}

std::array<double, 3> readTriple(JsonSection &block, const char *key,
                                 double max_magnitude, const char *rule) {
  std::array<double, 3> value{};
  if (!readFiniteNumbers(block.at(key), value, max_magnitude)) {
    failKey(block, key, rule);
  }
  return value;
}

} // namespace

std::ostream &operator<<(std::ostream &os, const CameraCalibration &camera) {
  const auto &t = camera.translation;
  const auto &r = camera.rotation;
  return os << camera.width << "x" << camera.height << " fx " << camera.fx
            << " fy " << camera.fy << " cx " << camera.cx << " cy " << camera.cy
            << " translation [" << t[0] << " " << t[1] << " " << t[2]
            << "] rotation [" << r[0] << " " << r[1] << " " << r[2]
            << "] time_offset_ms " << camera.time_offset_ms;
}

CameraCalibration parseCameraCalibration(JsonSection &block) {
  if (!block.value().isObject()) {
    throw std::runtime_error("Invalid " + block.name() +
                             " setting: expected an object");
  }
  block.rejectUnknownKeys({"width", "height", "fx", "fy", "cx", "cy",
                           "translation", "rotation", "time_offset_ms"},
                          "config");
  CameraCalibration camera;
  camera.width = readImageSide(block, "width");
  camera.height = readImageSide(block, "height");
  camera.fx = readFocalLength(block, "fx");
  camera.fy = readFocalLength(block, "fy");
  camera.cx = readNumber(block, "cx", kAnyNumber);
  camera.cy = readNumber(block, "cy", kAnyNumber);
  camera.translation =
      readTriple(block, "translation", kMaxTranslation,
                 "must be [x, y, z] in metres, each at most 10");
  camera.rotation = readTriple(block, "rotation", kAnyNumber,
                               "must be [roll, pitch, yaw] in radians");
  camera.time_offset_ms = readNumber(block, "time_offset_ms", kMaxTimeOffsetMs);
  return camera;
}

} // namespace mslam
