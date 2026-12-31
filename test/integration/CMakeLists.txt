# End-to-end integration tests: replay a recorded .pbscan through the full SLAM
# pipeline. They are slow and need the recordings (Git LFS), so they are opt-in:
#
#   cmake --preset gcc -DMSLAM_INTEGRATION_TESTS=ON
#   cmake --build --preset build-gcc
#   ctest --test-dir build/gcc -L integration
#
# With the option OFF (the default) they are neither built by the default build
# nor registered with CTest, so a plain `ctest` never runs them. They can still
# be built and run directly, with or without the option:
#
#   cmake --build --preset build-gcc --target integration-test
if(MSLAM_INTEGRATION_TESTS)
  add_executable(test_slam_integration
    test_slam_integration.cc)
else()
  add_executable(test_slam_integration EXCLUDE_FROM_ALL
    test_slam_integration.cc)
endif()

target_link_libraries(test_slam_integration
  slam slam_io maps mslam::config msensor::scan_recorder GTest::gtest_main)

# The recordings and config live in the repository, not the build tree.
target_compile_definitions(test_slam_integration
  PRIVATE MSLAM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")

# Localization: the recording localized in its own map, perturbed hints, the
# runtime switch and the cross-session pairs (docs/localization_history.md, Step 4e). A separate
# executable with the live-loop helpers of ReplayHarness.hh.
if(MSLAM_INTEGRATION_TESTS)
  add_executable(test_slam_localization
    test_slam_localization.cc)
else()
  add_executable(test_slam_localization EXCLUDE_FROM_ALL
    test_slam_localization.cc)
endif()
target_link_libraries(test_slam_localization
  slam slam_io maps mslam::config msensor::scan_recorder GTest::gtest_main)
target_compile_definitions(test_slam_localization
  PRIVATE MSLAM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")

# A saved run of a recording, and reading it back.
if(MSLAM_INTEGRATION_TESTS)
  add_executable(test_slam_run_folder
    test_slam_run_folder.cc)
else()
  add_executable(test_slam_run_folder EXCLUDE_FROM_ALL
    test_slam_run_folder.cc)
endif()
target_link_libraries(test_slam_run_folder
  slam slam_io slam_loader slam_run slam_live slam_dense maps mslam::config
  msensor::scan_recorder msensor::conversions msensor::bus GTest::gtest_main)
target_compile_definitions(test_slam_run_folder
  PRIVATE MSLAM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")

# One CTest entry per suite: the tests of a suite share its replays
# (SetUpTestSuite), which one process per test would repeat. The neighborhood
# suite replays a long outdoor recording (about 40 s) and gets its own entry, so
# `ctest -R SlamIntegration$` still runs the quick suite alone.
if(MSLAM_INTEGRATION_TESTS)
  add_test(NAME SlamIntegration COMMAND test_slam_integration
    --gtest_filter=SlamIntegration.*)
  add_test(NAME SlamIntegrationNeighborhood COMMAND test_slam_integration
    --gtest_filter=NeighborhoodLoopClosure.*)
  # The same recording with preprocessor.deskew_translation off, the older
  # rotation-only deskew (about 7 s); SlamIntegration runs the default, which
  # translates.
  add_test(NAME SlamIntegrationRotationOnlyDeskew COMMAND test_slam_integration
    --gtest_filter=SlamIntegrationRotationOnlyDeskew.*)
  # Localization (each suite shares its replays, about 10 to 15 s):
  # a recording in its own map, the runtime switch, and the `full-house` map
  # with the other recordings of that house.
  add_test(NAME SlamLocalization COMMAND test_slam_localization
    --gtest_filter=SlamLocalization.*)
  add_test(NAME SlamLocalizationSwitch COMMAND test_slam_localization
    --gtest_filter=SlamLocalizationSwitch.*)
  add_test(NAME SlamLocalizationCrossSession COMMAND test_slam_localization
    --gtest_filter=SlamLocalizationCrossSession.*)
  add_test(NAME SlamRunFolder COMMAND test_slam_run_folder)
  set_tests_properties(SlamRunFolder PROPERTIES LABELS integration)
  set_tests_properties(SlamIntegration SlamIntegrationNeighborhood
    SlamIntegrationRotationOnlyDeskew SlamLocalization SlamLocalizationSwitch
    SlamLocalizationCrossSession PROPERTIES LABELS integration)
endif()

# Build and run directly, without going through CTest.
add_custom_target(integration-test
  COMMAND $<TARGET_FILE:test_slam_integration>
  COMMAND $<TARGET_FILE:test_slam_localization>
  COMMAND $<TARGET_FILE:test_slam_run_folder>
  DEPENDS test_slam_integration test_slam_localization test_slam_run_folder
  USES_TERMINAL
  COMMENT "Running mslam integration tests")
