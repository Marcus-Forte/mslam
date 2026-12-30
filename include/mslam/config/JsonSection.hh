#pragma once

// What the readers of the JSON configurations share: a named object, its
// unknown keys and the tests of a value. Each reader words its own errors.

#include "jsoncpp/json/value.h"

#include <filesystem>
#include <initializer_list>
#include <span>
#include <string>
#include <string_view>

namespace mslam {

/// One object of a JSON configuration and its name for error messages.
/// Refers to the value: it must outlive the section.
class JsonSection {
public:
  /// @p name is empty for the top level.
  explicit JsonSection(Json::Value &object, std::string name = {});

  const std::string &name() const { return name_; }
  /// `section.key`, or `key` at the top level.
  std::string path(std::string_view key) const;

  /// The whole value: not an object when the file has something else there,
  /// null when it has nothing.
  const Json::Value &value() const { return object_; }
  bool has(const char *key) const { return object_.isMember(key); }
  /// The member @p key, added as null if absent (null tests as empty()).
  /// \throws Json::LogicError if the value is neither an object nor null.
  Json::Value &at(const char *key) { return object_[key]; }

  /// rejectUnknownKeys() of this object, under this name.
  void rejectUnknownKeys(std::initializer_list<std::string_view> known,
                         std::string_view what) const;

private:
  Json::Value &object_;
  std::string name_;
};

/// True for a JSON integer token; jsoncpp's isInt()/isIntegral() accept 2.0.
bool isIntegerToken(const Json::Value &value);

/// Reads an array of exactly `out.size()` finite numbers, each at most
/// @p max_magnitude in magnitude. False (and @p out untouched) for anything
/// else.
bool readFiniteNumbers(const Json::Value &value, std::span<double> out,
                       double max_magnitude);

/// Parses a JSON file with comments whose top level must be an object. A
/// repeated key is an error: the last one would silently win otherwise.
/// @p what names the kind of file in the messages.
/// \throws std::runtime_error if the file cannot be read or parsed.
Json::Value parseObjectFile(const std::filesystem::path &path,
                            std::string_view what);

} // namespace mslam
