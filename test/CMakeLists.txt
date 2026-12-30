find_package(GTest REQUIRED)

# mslam_add_test(<name> [SOURCE_DIR] <library>...)
#
# The GTest binary <name> from <name>.cc, linked against the libraries and
# gtest_main, with its tests registered with CTest. SOURCE_DIR defines
# MSLAM_SOURCE_DIR for tests that read files of the repository.
function(mslam_add_test name)
  cmake_parse_arguments(PARSE_ARGV 1 ARG "SOURCE_DIR" "" "")
  add_executable(${name} ${name}.cc)
  target_link_libraries(${name} ${ARG_UNPARSED_ARGUMENTS} GTest::gtest_main)
  if(ARG_SOURCE_DIR)
    target_compile_definitions(${name}
      PRIVATE MSLAM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
  endif()
  gtest_discover_tests(${name})
endfunction()

add_subdirectory(map)
add_subdirectory(integration)

# Utilities and configuration.
mslam_add_test(test_timing slam)
mslam_add_test(test_parallel slam)
mslam_add_test(test_command_line slam)
mslam_add_test(test_json_config SOURCE_DIR mslam::config)
mslam_add_test(test_json_section mslam::config)
# SOURCE_DIR: one test parses the shipped example config.
mslam_add_test(test_registration_config SOURCE_DIR mslam::config)

# Geometry and IMU.
mslam_add_test(test_points slam)
mslam_add_test(test_transform slam)
mslam_add_test(test_se3_manifold slam moptim)
mslam_add_test(test_imu_math slam)
mslam_add_test(test_imu_extrinsic slam)
mslam_add_test(test_imu_scan_sync slam)
mslam_add_test(test_imu_preintegration_factor slam moptim)

# Scan preprocessing.
mslam_add_test(test_preprocessor slam)
mslam_add_test(test_deskew slam)

# Registration.
mslam_add_test(test_correspondence_finder slam)
mslam_add_test(test_normal_estimator slam maps)
mslam_add_test(test_point_distance slam moptim)
mslam_add_test(test_icp_rounds slam maps)
mslam_add_test(test_registration slam maps)
mslam_add_test(test_scan_trust slam maps)
mslam_add_test(test_scan_sequence_registration slam maps)

# Estimator, pipeline and server.
mslam_add_test(test_slam slam)
mslam_add_test(test_trust_monitor slam)
mslam_add_test(test_status_report slam)
mslam_add_test(test_sensor_queue slam)
mslam_add_test(test_slam_pipeline slam slam_run maps msensor::bus)
mslam_add_test(test_keyframe_images slam msensor::interface)
mslam_add_test(test_slam_server slam slam_io maps mslam::config msensor::scan_recorder)
mslam_add_test(test_server_streams slam_io)
mslam_add_test(test_camera_relay slam slam_io msensor::sensors_grpc msensor::bus)

# Pose graph.
mslam_add_test(test_pose_graph_keyframes slam)
mslam_add_test(test_pose_graph_optimizer slam)
mslam_add_test(test_pose_graph_log slam)
mslam_add_test(test_pose_graph_publisher slam)
mslam_add_test(test_pose_graph_backend SOURCE_DIR slam slam_io)

# Localization.
mslam_add_test(test_alignment_decision slam)
mslam_add_test(test_initial_aligner slam maps)
mslam_add_test(test_localizer slam maps)
mslam_add_test(test_localization_map_loader slam slam_io slam_loader slam_run maps)
mslam_add_test(test_map_provenance slam slam_io)

# Files: point clouds, trajectories and the dense cloud.
mslam_add_test(test_point_cloud_io slam slam_io msensor::scan_recorder msensor::sensors_proto)
mslam_add_test(test_trajectory_export slam)
# These encode JPEGs too (JpegEncode.hh).
find_package(JPEG REQUIRED)
mslam_add_test(test_cloud_colorizer slam slam_dense JPEG::JPEG)
mslam_add_test(test_dense_cloud slam slam_io slam_dense msensor::scan_recorder JPEG::JPEG)
mslam_add_test(test_run_folder SOURCE_DIR slam slam_io slam_run slam_dense maps mslam::config msensor::scan_recorder msensor::sensors_proto)
mslam_add_test(test_live_runs slam slam_io slam_live maps mslam::config msensor::scan_recorder msensor::bus)
mslam_add_test(test_sensor_recording slam slam_io slam_live msensor::scan_recorder)

# The inputs of the tool, which are built with it, for one test.
target_sources(test_run_folder PRIVATE
  ${CMAKE_SOURCE_DIR}/src/slam/dense/DenseCloudInputs.cc)

# dense_cloud takes these from a run folder (here any directory) and refuses them.
function(add_dense_cloud_refusal name)
  add_test(NAME DenseCloudCli.Refuses${name}
    COMMAND dense_cloud ${CMAKE_CURRENT_SOURCE_DIR} ${ARGN} -o unused.ply)
  set_tests_properties(DenseCloudCli.Refuses${name} PROPERTIES
    PASS_REGULAR_EXPRESSION "cannot be given with a run folder")
endfunction()
add_dense_cloud_refusal(Config -c x)
add_dense_cloud_refusal(Trajectory -t x)
add_dense_cloud_refusal(NoDeskew --no-deskew)
add_dense_cloud_refusal(DeskewTranslation --deskew-translation off)

# Offline replay benchmark (not registered with CTest, built by default):
#   cmake --build --preset build-gcc --target bench_slam
add_executable(bench_slam bench_slam.cc)
target_link_libraries(bench_slam slam slam_io slam_loader slam_run maps mslam::config msensor::scan_recorder)

# Offline driver of the localization start's InitialAligner (not registered with
# CTest, built by default): cmake --build --preset build-gcc --target bench_align
add_executable(bench_align bench_align.cc)
target_link_libraries(bench_align slam slam_io maps mslam::config msensor::scan_recorder)

# How much of each scan lies on a map, for a trajectory (a diagnostic of the
# localization work, not registered with CTest, built by default).
add_executable(bench_coverage bench_coverage.cc)
target_link_libraries(bench_coverage slam slam_io slam_dense maps mslam::config msensor::scan_recorder)
