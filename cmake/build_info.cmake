# Script mode (cmake -P), run at every build: writes OUTPUT, the definition of
# mslam::buildCommit(), and only touches it when the text changes, so an
# unchanged commit relinks nothing.
#
# SOURCE_DIR, OUTPUT, COMMIT (MSLAM_COMMIT, may be empty), MOPTIM_DIR.

set(commit "unknown")
if(NOT "${COMMIT}" STREQUAL "")
  set(commit "${COMMIT}")
else()
  find_program(GIT git)
  # Without the check, git would answer for a repository above the sources.
  if(GIT AND EXISTS "${SOURCE_DIR}/.git")
    set(git "${GIT}" -c "safe.directory=${SOURCE_DIR}" -C "${SOURCE_DIR}")
    execute_process(COMMAND ${git} rev-parse HEAD
      RESULT_VARIABLE result OUTPUT_VARIABLE head
      OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    if(result EQUAL 0)
      # Only what goes into a build. A plain `git status` would run the Git LFS
      # filter over the recordings.
      execute_process(COMMAND ${git} diff --quiet HEAD --ignore-submodules=dirty
        -- CMakeLists.txt CMakePresets.json cmake grpc include src test
        third_party ":(exclude)test/data"
        RESULT_VARIABLE differs OUTPUT_QUIET ERROR_QUIET)
      get_filename_component(moptim "${MOPTIM_DIR}" REALPATH)
      get_filename_component(submodule "${SOURCE_DIR}/third_party/moptim"
        REALPATH)
      if(differs EQUAL 0 AND moptim STREQUAL submodule)
        set(commit "${head}")
      elseif(differs EQUAL 0 OR differs EQUAL 1)
        set(commit "${head}-dirty")
      endif()
    endif()
  endif()
endif()

file(CONFIGURE OUTPUT "${OUTPUT}" @ONLY CONTENT [[
#include "mslam/utils/BuildInfo.hh"

namespace mslam {

std::string_view buildCommit() { return "@commit@"; }

} // namespace mslam
]])
