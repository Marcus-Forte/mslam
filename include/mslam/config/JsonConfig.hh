#pragma once

#include "mslam/config/ConfigChecks.hh"
#include "mslam/config/Configuration.hh"

#include <filesystem>
#include <span>
#include <string>
#include <vector>

namespace mslam {

/// Reads a SLAM config (JSON, comments allowed). A key that is optional and
/// absent keeps the default of SlamConfiguration, except
/// `preprocessor.deskew_translation` (see PreprocessorParameters); a relative
/// `localization.map` is resolved against the file's directory, while a
/// relative `runs_folder` stays as written, so it is relative to the working
/// directory. The result has passed validateDeskewTranslation() and
/// validateLocalization().
/// \throws std::runtime_error naming the key for a missing or invalid one;
///         the errors of jsoncpp (also derived from std::exception) for a file
///         that cannot be read or parsed, or a value of the wrong type.
SlamConfiguration loadConfig(const std::filesystem::path &path);

/// The bytes of a config file.
/// \throws Json::RuntimeError if it cannot be read.
std::string readConfigText(const std::filesystem::path &path);

/// The configuration in @p text, as loadConfig() reads it from a file in
/// @p directory: a relative `localization.map` of the text is relative to
/// that directory. A relative `runs_folder` stays as written, relative to the
/// working directory. The @p overrides are applied on top; a map path of theirs
/// stays as given. `loadConfig(path)` is
/// `parseConfig(readConfigText(path), path.parent_path())`.
/// \throws as loadConfig().
SlamConfiguration parseConfig(const std::string &text,
                              const std::filesystem::path &directory,
                              std::span<const ConfigOverride> overrides = {});

/// Where a configuration came from: what a run folder keeps of it.
struct ConfigSource {
  std::string path;                      ///< as typed
  std::string text;                      ///< the file's bytes
  std::vector<ConfigOverride> overrides; ///< set on top, in order
};

} // namespace mslam
