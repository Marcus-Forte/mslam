# clang-tidy during compilation: with MSLAM_CLANG_TIDY ON, every mslam source is checked with
# the repository's .clang-tidy while it compiles (CMake's CXX_CLANG_TIDY). The findings are
# warnings in the build output; they do not fail the build.
#
# CMAKE_CXX_CLANG_TIDY only applies to targets created after it is set, so include this file
# after the third_party and grpc subdirectories: moptim, msensor, robin-map and the generated
# protobuf code are not checked, and neither are their headers (HeaderFilterRegex in .clang-tidy).
option(MSLAM_CLANG_TIDY "Run clang-tidy on mslam's own sources while compiling them" OFF)

if(MSLAM_CLANG_TIDY)
  find_program(MSLAM_CLANG_TIDY_EXE NAMES clang-tidy)
  if(MSLAM_CLANG_TIDY_EXE)
    set(CMAKE_CXX_CLANG_TIDY ${MSLAM_CLANG_TIDY_EXE} --quiet)
    message(STATUS "MSLAM_CLANG_TIDY is ON: compiling with ${MSLAM_CLANG_TIDY_EXE}")
  else()
    message(WARNING "MSLAM_CLANG_TIDY is ON but clang-tidy was not found; building without it")
  endif()
endif()
