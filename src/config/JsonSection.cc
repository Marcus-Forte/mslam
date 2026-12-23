#include "mslam/config/JsonSection.hh"

#include "mslam/config/Validation.hh"

#include <cmath>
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

} // namespace mslam
