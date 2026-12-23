#pragma once

// What the command-line tools and benchmarks share to read `argv`. It only
// walks and converts: usage texts, error texts and exit codes stay with each
// program, since they differ.

#include <charconv>
#include <cmath>
#include <cstdio>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace mslam::cli {

/// Walks the arguments after the program name, in order:
///
///     while (arguments.next()) { ... arguments.current() ... }
class Arguments {
public:
  Arguments(int argc, char *const *argv) : argc_(argc), argv_(argv) {}

  /// Moves to the next argument; false after the last one.
  bool next() { return ++index_ < argc_; }

  /// The argument next() or value() moved to.
  const char *current() const { return argv_[index_]; }

  /// Whether current() names an option: a '-' followed by something (a lone
  /// "-" is a positional argument).
  bool isOption() const {
    const std::string_view argument = current();
    return argument.size() > 1 && argument.front() == '-';
  }

  /// The value of the option at current(): consumes the next argument,
  /// whatever it looks like. nullptr when there is none.
  const char *value() { return index_ + 1 < argc_ ? argv_[++index_] : nullptr; }

  /// value(), reporting a missing one on stderr as
  /// `error: <option> needs a value`.
  const char *requiredValue() {
    const char *option = current();
    const char *given = value();
    if (given == nullptr) {
      std::fprintf(stderr, "error: %s needs a value\n", option);
    }
    return given;
  }

private:
  int argc_;
  char *const *argv_;
  int index_ = 0;
};

/// The whole of @p text as a number, by std::from_chars: no leading '+' or
/// space, no sign for an unsigned type. nullopt otherwise, or out of range.
/// A floating-point "inf" or "nan" is a number; the caller refuses it.
template <typename T> std::optional<T> parseNumber(std::string_view text) {
  T number{};
  const auto [end, error] =
      std::from_chars(text.data(), text.data() + text.size(), number);
  if (error != std::errc{} || end != text.data() + text.size()) {
    return std::nullopt;
  }
  return number;
}

/// Comma-separated finite numbers. A trailing comma is accepted; anything else
/// that is not a number, an empty field included, gives an empty list, as an
/// empty @p text does.
inline std::vector<double> parseNumberList(std::string_view text) {
  std::vector<double> numbers;
  std::stringstream stream{std::string(text)};
  std::string item;
  while (std::getline(stream, item, ',')) {
    const auto number = parseNumber<double>(item);
    if (!number || !std::isfinite(*number)) {
      return {};
    }
    numbers.push_back(*number);
  }
  return numbers;
}

/// "on" or "off"; nullopt otherwise.
inline std::optional<bool> parseOnOff(std::string_view text) {
  if (text == "on") {
    return true;
  }
  if (text == "off") {
    return false;
  }
  return std::nullopt;
}

} // namespace mslam::cli
