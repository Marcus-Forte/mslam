#include "mslam/config/JsonSection.hh"

#include "jsoncpp/json/reader.h"
#include "mslam/config/Validation.hh"

#include <cmath>
#include <fstream>
#include <stdexcept>
#include <utility>

namespace mslam {

JsonSection::JsonSection(Json::Value &object, std::string name)
    : object_(object), name_(std::move(name)) {}

std::string JsonSection::path(std::string_view key) const {
  return name_.empty() ? std::string(key) : name_ + "." + std::string(key);
}

void JsonSection::rejectUnknownKeys(
    std::initializer_list<std::string_view> known,
    std::string_view what) const {
  mslam::rejectUnknownKeys(object_, name_, known, what);
}

bool isIntegerToken(const Json::Value &value) {
  return value.type() == Json::intValue || value.type() == Json::uintValue;
}

bool readFiniteNumbers(const Json::Value &value, std::span<double> out,
                       double max_magnitude) {
  if (!value.isArray() || value.size() != out.size()) {
    return false;
  }
  for (Json::ArrayIndex i = 0; i < value.size(); ++i) {
    if (!value[i].isNumeric() || !std::isfinite(value[i].asDouble()) ||
        !(std::abs(value[i].asDouble()) <= max_magnitude)) {
      return false;
    }
  }
  for (Json::ArrayIndex i = 0; i < value.size(); ++i) {
    out[i] = value[i].asDouble();
  }
  return true;
}

Json::Value parseObjectFile(const std::filesystem::path &path,
                            std::string_view what) {
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("cannot open " + std::string(what) + " " +
                             path.string());
  }
  Json::CharReaderBuilder builder;
  builder["allowComments"] = true;
  builder["rejectDupKeys"] = true;
  Json::Value root;
  std::string errors;
  if (!Json::parseFromStream(builder, file, &root, &errors)) {
    throw std::runtime_error("cannot parse " + std::string(what) + " " +
                             path.string() + ": " + errors);
  }
  if (!root.isObject()) {
    throw std::runtime_error(std::string(what) + " " + path.string() +
                             ": the top level must be an object");
  }
  return root;
}

} // namespace mslam
