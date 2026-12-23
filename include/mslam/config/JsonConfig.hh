#pragma once

#include "mslam/config/ConfigChecks.hh"
#include "mslam/config/Configuration.hh"

#include <filesystem>

namespace mslam {

/// Reads a SLAM config (JSON, comments allowed). A key that is optional and
/// absent keeps the default of SlamConfiguration, except
/// `preprocessor.deskew_translation` (see PreprocessorParameters); a relative
/// `localization.map` is resolved against the file's directory. The result has
/// passed validateDeskewTranslation() and validateLocalization().
/// \throws std::runtime_error naming the key for a missing or invalid one;
///         the errors of jsoncpp (also derived from std::exception) for a file
///         that cannot be read or parsed, or a value of the wrong type.
SlamConfiguration loadConfig(const std::filesystem::path &path);

} // namespace mslam
