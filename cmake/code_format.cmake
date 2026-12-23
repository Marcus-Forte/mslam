find_program(FORMATTER clang-format)

if(FORMATTER)
  # Only mslam's own source directories: a glob of the whole tree also formats
  # other checkouts (.claude/worktrees) and installed packages (.venv).
  # CONFIGURE_DEPENDS keeps the list from going stale when files come or go.
  set(FORMAT_PATTERNS)
  foreach(dir include src test)
    list(APPEND FORMAT_PATTERNS
      ${CMAKE_CURRENT_SOURCE_DIR}/${dir}/*.cc
      ${CMAKE_CURRENT_SOURCE_DIR}/${dir}/*.hh)
  endforeach()
  file(GLOB_RECURSE SRC_FILES CONFIGURE_DEPENDS ${FORMAT_PATTERNS})

  add_custom_target(format-mslam ALL
    clang-format -i ${SRC_FILES})
endif()