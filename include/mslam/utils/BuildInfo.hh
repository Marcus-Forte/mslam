#pragma once

#include <string_view>

namespace mslam {

/// The commit this build was made from (library mslam_build_info): 40 hex
/// digits, with "-dirty" appended when the sources differ from it, or
/// "unknown". The CMake cache variable MSLAM_COMMIT, when set, is returned as
/// it is.
std::string_view buildCommit();

} // namespace mslam
